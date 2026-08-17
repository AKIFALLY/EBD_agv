"""PLC 非同步請求看門狗

背景
----
AGV 節點對 PLC 的讀寫全部走 ``PlcClient`` 的非同步介面，慣用寫法是
「發送前設旗標 / step，收到 callback 才清掉」。只要 callback 沒有被呼叫，
旗標就永遠停在「進行中」，該條通訊路徑從此停擺，而且不會有任何錯誤訊息。

callback 收不到的實際成因至少有三種：

1. ``PlcClient._call_async`` 在 service 尚未就緒時直接 return，callback
   根本不會被呼叫，但呼叫端已經把旗標設成進行中。
2. 節點所有 timer 與 service client 共用預設的 MutuallyExclusiveCallbackGroup，
   一旦有 callback 長時間阻塞（例如同步的 ``requests`` 呼叫），
   PLC 的回應 callback 會被餓死。
3. 回應本身遺失（PLC 斷線、plc_service 重啟）。

本模組以壁鐘時間偵測逾時：請求發出時登記 deadline，逾時後呼叫註冊的重置
函式，讓狀態機回到可重試的狀態，使 PLC 通訊能自行恢復。

刻意使用 ``time.monotonic()`` 而非計數 tick —— 節點被阻塞時看門狗自己的
timer callback 也會被延遲，用 tick 計數會連帶低估經過時間，正好在最需要
它的情境下失效。
"""

import time


class PlcRequestWatchdog:
    """追蹤進行中的 PLC 非同步請求，逾時後自動重置呼叫端狀態。

    用法::

        watchdog = PlcRequestWatchdog(node)
        watchdog.register('read_status', self._reset_read_status, timeout_sec=2.0)

        # 發送請求
        if self.plc_client.async_read_continuous_byte(..., callback=cb):
            self.requesting = True
            watchdog.begin('read_status')

        # callback 中
        self.requesting = False
        watchdog.end('read_status')
    """

    #: 連續逾時達此次數時，升級為「PLC 通訊中斷」等級的日誌
    DISCONNECT_THRESHOLD = 3

    def __init__(self, node, default_timeout_sec=3.0):
        self.node = node
        self.default_timeout_sec = default_timeout_sec

        self._handlers = {}            # name -> (reset_fn, timeout_sec)
        self._deadlines = {}           # name -> monotonic deadline
        self._consecutive_timeouts = {}  # name -> 連續逾時次數
        self.total_timeouts = {}       # name -> 累計逾時次數（診斷用）

    def register(self, name, reset_fn, timeout_sec=None):
        """註冊一條 PLC 請求路徑與它的重置方式。

        同一個節點上可能有多個 Robot / HokuyoDMS8Bit 實例，名稱重複時會自動
        加上 ``#2``、``#3`` 後綴，呼叫端必須改用回傳值當作後續的識別名稱。

        Args:
            name: 路徑識別名稱（例如 'read_status'）
            reset_fn: 逾時時呼叫的重置函式，需將呼叫端旗標 / step 歸零
            timeout_sec: 此路徑的逾時秒數，None 表示採用預設值

        Returns:
            str: 實際登記的名稱（可能帶有去重後綴）
        """
        unique_name = name
        suffix = 2
        while unique_name in self._handlers:
            unique_name = f"{name}#{suffix}"
            suffix += 1

        self._handlers[unique_name] = (
            reset_fn,
            self.default_timeout_sec if timeout_sec is None else timeout_sec,
        )
        self._consecutive_timeouts[unique_name] = 0
        self.total_timeouts[unique_name] = 0
        return unique_name

    def begin(self, name):
        """標記請求已送出，開始計時。"""
        handler = self._handlers.get(name)
        if handler is None:
            self.node.get_logger().warn(f"⚠️ PLC 看門狗: 未註冊的請求名稱 '{name}'")
            return
        self._deadlines[name] = time.monotonic() + handler[1]

    def end(self, name):
        """標記請求已完成（收到 callback），停止計時。"""
        if self._deadlines.pop(name, None) is not None:
            # 有收到回應才算恢復，重置連續逾時計數
            if self._consecutive_timeouts.get(name, 0) > 0:
                self.node.get_logger().info(f"✅ PLC 請求恢復正常: {name}")
                self._consecutive_timeouts[name] = 0

    def is_pending(self, name):
        """該路徑是否有進行中的請求。"""
        return name in self._deadlines

    def check(self):
        """檢查所有進行中的請求是否逾時，供 timer 週期呼叫。"""
        now = time.monotonic()
        for name, deadline in list(self._deadlines.items()):
            if now < deadline:
                continue

            del self._deadlines[name]
            overdue_ms = (now - deadline) * 1000
            self._consecutive_timeouts[name] = self._consecutive_timeouts.get(name, 0) + 1
            self.total_timeouts[name] = self.total_timeouts.get(name, 0) + 1
            consecutive = self._consecutive_timeouts[name]

            self.node.get_logger().error(
                f"⏱️ PLC 請求逾時: {name} (超時 {overdue_ms:.0f} ms, "
                f"連續 {consecutive} 次, 累計 {self.total_timeouts[name]} 次) → 重置狀態並重試"
            )

            if consecutive == self.DISCONNECT_THRESHOLD:
                self.node.get_logger().error(
                    f"🔌 PLC 通訊疑似中斷: {name} 已連續逾時 {consecutive} 次，"
                    f"請檢查 plc_service 節點與 PLC 實體連線"
                )

            reset_fn = self._handlers[name][0]
            try:
                reset_fn()
            except Exception as e:
                self.node.get_logger().error(f"❌ PLC 看門狗重置 '{name}' 時發生例外: {e}")

    def reset_all(self, reason=""):
        """強制重置所有進行中的請求（例如狀態機重新初始化時）。"""
        for name in list(self._deadlines.keys()):
            del self._deadlines[name]
            try:
                self._handlers[name][0]()
            except Exception as e:
                self.node.get_logger().error(f"❌ PLC 看門狗重置 '{name}' 時發生例外: {e}")
        if reason:
            self.node.get_logger().info(f"🔄 PLC 看門狗已重置所有請求: {reason}")

    def pending_names(self):
        """目前進行中的請求名稱清單（診斷用）。"""
        return list(self._deadlines.keys())
