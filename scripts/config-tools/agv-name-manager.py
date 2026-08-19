#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RosAGV AGV 名稱管理工具

只處理 AGV 名稱真正的兩個來源檔案：

  1. app/config/local/device.yaml        → agv_name（本機身份，決定一切衍生值）
  2. app/config/agv/{name}_config.yaml   → 檔名 + 頂層 key + device_id

其餘設定檔（hardware_mapping / ct_task_allocation / node_registry /
hokuyo_dms / web_api_config）是舊廠 loader-cargo-unloader 命名的產物，
本專案的車輛不經過它們，故不在處理範圍。

資料庫 agv.name 與 PLC DM7600 位於系統外，工具只提示不代勞。

用法（在宿主機 ~/EBD_agv 執行）：
    scripts/config-tools/agv-name-manager.py status
    scripts/config-tools/agv-name-manager.py list
    scripts/config-tools/agv-name-manager.py new FORK03
    scripts/config-tools/agv-name-manager.py rename FORK01 FORK03
    scripts/config-tools/agv-name-manager.py use FORK03
    scripts/config-tools/agv-name-manager.py fix
"""

import argparse
import datetime
import os
import re
import shutil
import subprocess
import sys

# ============================================================================
# 常數
# ============================================================================

C_RED = '\033[0;31m'
C_GREEN = '\033[0;32m'
C_YELLOW = '\033[1;33m'
C_BLUE = '\033[0;34m'
C_CYAN = '\033[0;36m'
C_DIM = '\033[2m'
C_NC = '\033[0m'

DEVICE_YAML = 'app/config/local/device.yaml'
DEVICE_YAML_EXAMPLE = 'app/config/local.example/device.yaml'
AGV_CONFIG_DIR = 'app/config/agv'

# 名稱前綴 → launch package
# 參考 app/scripts/config_driven_device_detector.bash 的 derive_values_from_agv_name()
LAUNCH_PACKAGE_MAP = {
    'loader': 'loader_agv',
    'cargo': 'cargo_mover_agv',
    'unloader': 'unloader_agv',
}
FALLBACK_LAUNCH_PACKAGE = 'loader_agv'

REPO_ROOT = None  # 於 main() 設定


# ============================================================================
# 共用工具
# ============================================================================

def info(msg):
    print("{}[INFO]{} {}".format(C_BLUE, C_NC, msg))


def ok(msg):
    print("{}[ OK ]{} {}".format(C_GREEN, C_NC, msg))


def warn(msg):
    print("{}[WARN]{} {}".format(C_YELLOW, C_NC, msg))


def err(msg):
    print("{}[FAIL]{} {}".format(C_RED, C_NC, msg))


def header(title):
    print("")
    print("{}{}{}".format(C_CYAN, "=" * 74, C_NC))
    print("{}  {}{}".format(C_CYAN, title, C_NC))
    print("{}{}{}".format(C_CYAN, "=" * 74, C_NC))


def abs_path(rel):
    return os.path.join(REPO_ROOT, rel)


def read_text(rel):
    with open(abs_path(rel), 'r', encoding='utf-8') as f:
        return f.read()


def write_text(rel, content):
    with open(abs_path(rel), 'w', encoding='utf-8') as f:
        f.write(content)


def backup_file(rel, stamp, enabled):
    if not enabled or not os.path.exists(abs_path(rel)):
        return None
    src = abs_path(rel)
    dst = "{}.bak.{}".format(src, stamp)
    shutil.copy2(src, dst)
    return dst


def confirm(prompt, assume_yes):
    if assume_yes:
        return True
    try:
        ans = input("{}{}{} [y/N] ".format(C_YELLOW, prompt, C_NC)).strip().lower()
    except (EOFError, KeyboardInterrupt):
        print("")
        return False
    return ans in ('y', 'yes')


def show_diff(rel, old_text, new_text):
    """印出變更行對照。"""
    old_lines = old_text.splitlines()
    new_lines = new_text.splitlines()
    for idx, (o, n) in enumerate(zip(old_lines, new_lines), start=1):
        if o != n:
            print("        {}:{}".format(rel, idx))
            print("          {}- {}{}".format(C_RED, o.rstrip(), C_NC))
            print("          {}+ {}{}".format(C_GREEN, n.rstrip(), C_NC))


def validate_name(name):
    """只檢查字元合法性；命名風格不強制。"""
    if not re.match(r'^[A-Za-z][0-9A-Za-z_]*$', name):
        err("名稱 '{}' 含有非法字元（需以英文字母開頭，只允許英數與底線）".format(name))
        return False
    return True


def launch_package_for(name):
    """回傳 (package, 是否為 fallback)。"""
    lower = name.lower()
    for prefix, pkg in LAUNCH_PACKAGE_MAP.items():
        if lower.startswith(prefix):
            return pkg, False
    return FALLBACK_LAUNCH_PACKAGE, True


def config_rel(name):
    return '{}/{}_config.yaml'.format(AGV_CONFIG_DIR, name)


def get_current_name():
    """讀取 device.yaml 的 agv_name。"""
    if not os.path.exists(abs_path(DEVICE_YAML)):
        return None
    for line in read_text(DEVICE_YAML).splitlines():
        m = re.match(r'^\s*agv_name\s*:\s*["\']?([^"\'#\s]+)["\']?', line)
        if m:
            return m.group(1)
    return None


def get_top_key(rel):
    """取得參數檔的頂層 key（第一個不縮排的 mapping key）。"""
    for line in read_text(rel).splitlines():
        m = re.match(r'^([0-9A-Za-z_]+):\s*$', line)
        if m:
            return m.group(1)
    return None


def get_device_id(rel):
    m = re.search(r'^\s*device_id\s*:\s*["\']?([^"\'#\s]+)["\']?', read_text(rel), re.M)
    return m.group(1) if m else None


def list_config_names():
    """列出 app/config/agv 底下所有 AGV 參數檔的名稱。"""
    d = abs_path(AGV_CONFIG_DIR)
    if not os.path.isdir(d):
        return []
    names = []
    for fn in sorted(os.listdir(d)):
        m = re.match(r'^(.+)_config\.yaml$', fn)
        if m and m.group(1) != 'base':
            names.append(m.group(1))
    return names


def read_identity_cache():
    """讀取容器啟動時產生的 /app/.agv_identity 快取。"""
    rel = 'app/.agv_identity'
    if not os.path.exists(abs_path(rel)):
        return {}
    data = {}
    for line in read_text(rel).splitlines():
        m = re.match(r'^([A-Z_]+)=(.*)$', line)
        if m:
            data[m.group(1)] = m.group(2).strip('"')
    return data


# ============================================================================
# 參數檔內容處理
# ============================================================================

CONFIG_TEMPLATE = """
{name}:
  agv_core_node:
    ros__parameters:
      device_id: "{name}"
      device_type: "{device_type}"
      description: "{description}"
{room_line}      max_speed: {max_speed}
      max_payload: {max_payload}
      safety_distance: {safety_distance}

  plc_service:
    ros__parameters:
      plc_ip: "{plc_ip}"
      plc_port: {plc_port}
"""


def render_config(name, device_type, description, room_id, plc_ip, plc_port,
                  max_speed, max_payload, safety_distance):
    room_line = '      room_id: {}\n'.format(room_id) if room_id is not None else ''
    return CONFIG_TEMPLATE.format(
        name=name, device_type=device_type, description=description,
        room_line=room_line, plc_ip=plc_ip, plc_port=plc_port,
        max_speed=max_speed, max_payload=max_payload,
        safety_distance=safety_distance)


def retarget_config(text, new_name):
    """把參數檔的頂層 key 與 device_id 改成 new_name。"""
    total = 0
    text, n = re.subn(r'^[0-9A-Za-z_]+:\s*$',
                      '{}:'.format(new_name), text, count=1, flags=re.M)
    total += n
    text, n = re.subn(r'^(\s*device_id\s*:\s*)["\']?[^"\'#\s]+["\']?\s*$',
                      lambda m: '{}"{}"'.format(m.group(1), new_name),
                      text, count=1, flags=re.M)
    total += n
    return text, total


def set_device_yaml_name(text, new_name):
    """只改 agv_name 的值，說明用的註解保持原樣。"""
    new_text, n = re.subn(r'^(\s*agv_name\s*:\s*).*$',
                          lambda m: '{}"{}"'.format(m.group(1), new_name),
                          text, count=1, flags=re.M)
    if n == 0:
        new_text = text.rstrip('\n') + '\nagv_name: "{}"\n'.format(new_name)
        n = 1
    return new_text, n


# ============================================================================
# 變更套用
# ============================================================================

def apply_changes(edits, creates, moves, args):
    """統一的預覽 / 確認 / 寫入流程。

    edits:   [(rel, new_text, desc)]
    creates: [(rel, content, desc)]
    moves:   [(old_rel, new_rel)]
    """
    if not edits and not creates and not moves:
        info("沒有需要變更的項目")
        return 0

    print("")
    print("  {}變更計畫:{}".format(C_BLUE, C_NC))
    for rel, content, desc in creates:
        print("    {}[建立]{} {}  {}{}{}".format(C_GREEN, C_NC, rel, C_DIM, desc, C_NC))
    for rel, new_text, desc in edits:
        print("    {}[修改]{} {}  {}{}{}".format(C_CYAN, C_NC, rel, C_DIM, desc, C_NC))
        show_diff(rel, read_text(rel), new_text)
    for src, dst in moves:
        print("    {}[更名]{} {} → {}".format(C_CYAN, C_NC, src, dst))

    if args.dry_run:
        for rel, content, desc in creates:
            print("")
            print("  {}--- {} ---{}".format(C_CYAN, rel, C_NC))
            print(content)
        print("")
        info("--dry-run：未寫入任何檔案")
        return 0

    print("")
    if not confirm("確認執行？", args.yes):
        info("已取消")
        return 1

    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    print("")
    for rel, content, desc in creates:
        parent = os.path.dirname(abs_path(rel))
        if parent and not os.path.isdir(parent):
            os.makedirs(parent)
        write_text(rel, content)
        ok("建立 {}".format(rel))
    for rel, new_text, desc in edits:
        bak = backup_file(rel, stamp, not args.no_backup)
        write_text(rel, new_text)
        ok("更新 {}{}".format(rel, "  (備份: " + os.path.basename(bak) + ")" if bak else ""))
    for src, dst in moves:
        move_file(src, dst)
        ok("更名 {} → {}".format(src, dst))
    return 0


def move_file(src_rel, dst_rel):
    """優先用 git mv 保留追蹤，失敗則退回 shutil。"""
    src, dst = abs_path(src_rel), abs_path(dst_rel)
    try:
        subprocess.check_call(['git', 'mv', src, dst], cwd=REPO_ROOT,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except (subprocess.CalledProcessError, OSError):
        shutil.move(src, dst)


# ============================================================================
# status
# ============================================================================

def cmd_status(args):
    header("AGV 名稱檢查")

    current = get_current_name()
    if not current:
        err("找不到 {} 或其中的 agv_name".format(DEVICE_YAML))
        print("     這台機器尚未設定身份，manage_agv_launch start 會直接報錯。")
        print("     請執行： {} use <名稱>".format(sys.argv[0]))
        return 1

    pkg, is_fallback = launch_package_for(current)

    print("")
    print("  設定檔名稱    : {}{}{}   {}({}){}".format(
        C_GREEN, current, C_NC, C_DIM, DEVICE_YAML, C_NC))
    if is_fallback:
        print("  launch package: {}  {}(名稱前綴不符 loader/cargo/unloader，fallback){}".format(
            pkg, C_DIM, C_NC))
    else:
        print("  launch package: {}".format(pkg))

    # 容器身份快取（上次啟動時產生）
    identity = read_identity_cache()
    if identity:
        cached = identity.get('AGV_NAME')
        when = identity.get('IDENTIFICATION_TIME', '未知')
        if cached == current:
            print("  容器身份快取  : {} {}(app/.agv_identity){}".format(cached, C_DIM, C_NC))
        else:
            print("  容器身份快取  : {}{}{}  {}← 與設定檔不一致{}".format(
                C_RED, cached, C_NC, C_RED, C_NC))
            print("                  {}產生於 {}，尚未重啟容器；{}".format(C_DIM, when, C_NC))
            print("                  {}目前容器內 $AGV_NAME 實際是 {}{}".format(C_DIM, cached, C_NC))

    print("")
    print("  {}參數檔:{}".format(C_BLUE, C_NC))
    problems = 0
    rel = config_rel(current)

    if not os.path.exists(abs_path(rel)):
        err("{} 不存在".format(rel))
        print("       plc_service 拿不到 plc_ip / plc_port，PLC 連線會失敗")
        print("       建立方式： {} new {}".format(sys.argv[0], current))
        problems += 1
    else:
        top = get_top_key(rel)
        dev_id = get_device_id(rel)
        if top == current:
            ok("{} 頂層 key = {}".format(rel, top))
        else:
            err("{} 頂層 key 是 '{}'，應為 '{}'".format(rel, top, current))
            print("       ROS 2 參數檔的頂層 key 必須等於 namespace，否則節點吃不到參數")
            print("       修正方式： {} fix {}".format(sys.argv[0], current))
            problems += 1
        if dev_id == current:
            ok("{} device_id = {}".format(rel, dev_id))
        else:
            warn("{} device_id 是 '{}'，建議改為 '{}'".format(rel, dev_id, current))
        content = read_text(rel)
        if 'plc_ip' not in content:
            err("  └ 缺少 plc_ip")
            problems += 1

    print("")
    print("  {}系統外項目（工具無法檢查）:{}".format(C_YELLOW, C_NC))
    print("    • 資料庫 agv 表要有 name='{}' 且 enable=1".format(current))
    print("        docker compose -f docker-compose.agvc.yml exec postgres \\")
    print("          psql -U agvc -d agvc -c \"SELECT id,name,model,enable FROM agv;\"")
    print("    • 車上 PLC DM7600 的字串要是 '{}'".format(current))

    print("")
    if problems:
        err("發現 {} 項問題".format(problems))
        return 1
    ok("檢查通過")
    return 0


# ============================================================================
# list
# ============================================================================

def cmd_list(args):
    header("app/config/agv 底下的 AGV 參數檔")

    current = get_current_name()
    names = list_config_names()
    if not names:
        warn("沒有找到任何參數檔")
        return 0

    print("")
    print("  {:<12} {:<12} {:<12} {}".format("名稱", "頂層 key", "device_id", ""))
    print("  {}".format("-" * 60))
    for name in names:
        rel = config_rel(name)
        top = get_top_key(rel) or '(無)'
        dev_id = get_device_id(rel) or '(無)'
        flags = []
        if name == current:
            flags.append("{}← 本機{}".format(C_GREEN, C_NC))
        if top != name:
            flags.append("{}頂層 key 不符{}".format(C_RED, C_NC))
        if dev_id != name:
            flags.append("{}device_id 不符{}".format(C_YELLOW, C_NC))
        print("  {:<12} {:<12} {:<12} {}".format(name, top, dev_id, "  ".join(flags)))

    print("")
    if current and current not in names:
        warn("本機名稱 '{}' 沒有對應的參數檔".format(current))
    return 0


# ============================================================================
# new
# ============================================================================

def cmd_new(args):
    name = args.name
    header("建立 AGV 參數檔：{}".format(name))

    if not validate_name(name):
        return 1

    rel = config_rel(name)
    if os.path.exists(abs_path(rel)) and not args.force:
        err("{} 已存在".format(rel))
        print("     要覆蓋請加 --force，或用 {} fix {} 修正既有內容".format(sys.argv[0], name))
        return 1

    device_type = args.type or re.sub(r'\d+$', '', name).upper() or 'GENERIC'
    description = args.description or '{} AGV {}'.format(device_type, name)
    pkg, is_fallback = launch_package_for(name)

    # 以既有參數檔為模板時，沿用其數值
    if args.template:
        tpl_rel = config_rel(args.template)
        if not os.path.exists(abs_path(tpl_rel)):
            err("模板不存在: {}".format(tpl_rel))
            return 1
        content, n = retarget_config(read_text(tpl_rel), name)
        if n < 2:
            warn("模板的頂層 key 或 device_id 格式不如預期，請檢查產生結果")
        source_note = '複製自 {}'.format(tpl_rel)
    else:
        content = render_config(
            name=name, device_type=device_type, description=description,
            room_id=args.room, plc_ip=args.plc_ip, plc_port=args.plc_port,
            max_speed=args.max_speed, max_payload=args.max_payload,
            safety_distance=args.safety_distance)
        source_note = '內建模板'

    print("")
    print("  device_type   : {}".format(device_type))
    print("  PLC           : {}:{}".format(args.plc_ip, args.plc_port))
    if args.room is not None:
        print("  room_id       : {}".format(args.room))
    print("  launch package: {}{}".format(
        pkg, "  (名稱前綴不符，由 detector fallback 決定)" if is_fallback else ""))

    creates = []
    edits = []
    if os.path.exists(abs_path(rel)):
        edits.append((rel, content, source_note))
    else:
        creates.append((rel, content, source_note))

    if args.use:
        edit = build_device_yaml_edit(name)
        if edit:
            edits.append(edit)

    rc = apply_changes(edits, creates, [], args)
    if rc == 0 and not args.dry_run:
        print("")
        ok("完成")
    if rc == 0:
        print_followup(name, created=True, description=description)
    return rc


# ============================================================================
# rename
# ============================================================================

def cmd_rename(args):
    old, new = args.old_name, args.new_name
    header("AGV 改名：{} → {}".format(old, new))

    if old == new:
        err("新舊名稱相同")
        return 1
    if not validate_name(new):
        return 1

    old_rel, new_rel = config_rel(old), config_rel(new)
    if os.path.exists(abs_path(new_rel)):
        err("{} 已存在，請先處理".format(new_rel))
        return 1

    edits, moves = [], []

    # 1) 參數檔：內容改名 + 檔名更名
    if os.path.exists(abs_path(old_rel)):
        content, n = retarget_config(read_text(old_rel), new)
        if n == 0:
            warn("{} 的頂層 key / device_id 格式不如預期".format(old_rel))
        edits.append((old_rel, content, '頂層 key + device_id'))
        moves.append((old_rel, new_rel))
    else:
        warn("{} 不存在，改名後請用 new 指令建立".format(old_rel))

    # 2) device.yaml：只有本機正是這台車時才改
    current = get_current_name()
    if current == old:
        edit = build_device_yaml_edit(new)
        if edit:
            edits.append(edit)
    else:
        info("本機身份是 '{}'，非 '{}' → 不動 {}".format(
            current or '(未設定)', old, DEVICE_YAML))

    if not edits and not moves:
        err("找不到 '{}' 的任何設定".format(old))
        return 1

    pkg_old, _ = launch_package_for(old)
    pkg_new, fb_new = launch_package_for(new)
    if pkg_old != pkg_new:
        print("")
        warn("launch package 會從 {} 變成 {}{}".format(
            pkg_old, pkg_new, "（fallback 值）" if fb_new else ""))

    rc = apply_changes(edits, creates=[], moves=moves, args=args)
    if rc == 0 and not args.dry_run:
        print("")
        ok("改名完成")
    if rc == 0:
        print_followup(new, old=old)
    return rc


# ============================================================================
# use
# ============================================================================

def build_device_yaml_edit(name):
    """產生 device.yaml 的變更；檔案不存在時回傳 None（由呼叫端建立）。"""
    if not os.path.exists(abs_path(DEVICE_YAML)):
        return None
    original = read_text(DEVICE_YAML)
    new_text, n = set_device_yaml_name(original, name)
    if n == 0 or new_text == original:
        return None
    return (DEVICE_YAML, new_text, 'agv_name → {}'.format(name))


def cmd_use(args):
    name = args.name
    header("切換本機 AGV 身份 → {}".format(name))

    if not validate_name(name):
        return 1

    current = get_current_name()
    if current == name:
        info("本機已經是 {}".format(name))
        return 0

    rel = config_rel(name)
    if not os.path.exists(abs_path(rel)):
        err("{} 不存在".format(rel))
        print("     請先執行： {} new {}".format(sys.argv[0], name))
        if not args.force:
            return 1
        warn("已指定 --force，仍繼續切換")

    print("")
    print("  目前: {}".format(current or '(未設定)'))
    print("  變更: {}{}{}".format(C_GREEN, name, C_NC))

    edits, creates = [], []
    edit = build_device_yaml_edit(name)
    if edit:
        edits.append(edit)
    else:
        # device.yaml 不存在：由範本或最小內容建立
        example = abs_path(DEVICE_YAML_EXAMPLE)
        if os.path.exists(example):
            with open(example, 'r', encoding='utf-8') as f:
                content, _ = set_device_yaml_name(f.read(), name)
            note = '由 {} 建立'.format(DEVICE_YAML_EXAMPLE)
        else:
            content = 'agv_name: "{}"\n'.format(name)
            note = '建立最小設定'
        creates.append((DEVICE_YAML, content, note))

    rc = apply_changes(edits, creates, [], args)
    if rc == 0 and not args.dry_run:
        print("")
        ok("切換完成")
    if rc == 0:
        print_followup(name)
    return rc


# ============================================================================
# fix
# ============================================================================

def cmd_fix(args):
    header("修正參數檔的頂層 key / device_id")

    names = [args.name] if args.name else list_config_names()
    if not names:
        warn("沒有找到任何參數檔")
        return 0

    edits = []
    for name in names:
        rel = config_rel(name)
        if not os.path.exists(abs_path(rel)):
            err("{} 不存在".format(rel))
            return 1
        top, dev_id = get_top_key(rel), get_device_id(rel)
        if top == name and dev_id == name:
            continue
        content, _ = retarget_config(read_text(rel), name)
        issues = []
        if top != name:
            issues.append("頂層 key {} → {}".format(top, name))
        if dev_id != name:
            issues.append("device_id {} → {}".format(dev_id, name))
        edits.append((rel, content, '、'.join(issues)))

    if not edits:
        ok("所有參數檔的頂層 key 與 device_id 都正確")
        return 0

    rc = apply_changes(edits, creates=[], moves=[], args=args)
    if rc == 0 and not args.dry_run:
        print("")
        ok("修正完成（參數檔內容變更需重啟 AGV Launch 才生效）")
    return rc


# ============================================================================
# 後續步驟提示
# ============================================================================

def print_followup(name, old=None, created=False, description=None):
    header("系統外的後續步驟")

    print("")
    print("  {}1. 資料庫 agv 表{}".format(C_YELLOW, C_NC))
    print("     狀態機用 agv_name 比對任務、RCS 用 agv.name 比對 PLC 回報的 AGV_ID。")
    print("")
    if old:
        print("       UPDATE agv SET name='{}' WHERE name='{}';".format(name, old))
        print("       {}（task.agv_id 是 FK 指向 agv.id，改 name 不會斷掉任務關聯）{}".format(
            C_DIM, C_NC))
    elif created:
        print("       INSERT INTO agv (name, description, model, x, y, heading, enable)")
        print("       SELECT '{}', '{}', '{}', 0, 0, 0, 1".format(
            name, description or name, name))
        print("       WHERE NOT EXISTS (SELECT 1 FROM agv WHERE name='{}');".format(name))
    else:
        print("       SELECT id,name,model,enable FROM agv WHERE name='{}';".format(name))
    print("")
    print("       docker compose -f docker-compose.agvc.yml exec postgres \\")
    print("         psql -U agvc -d agvc -c \"<上面的 SQL>\"")

    print("")
    print("  {}2. 車上 PLC DM7600（20 words 字串）{}".format(C_YELLOW, C_NC))
    print("     寫入 '{}'。agv_node_base.py 讀這個值當 msg.agv_id，".format(name))
    print("     RCS 用它比對 agv.name；不一致 → AGV 在地圖上不會更新位置。")

    print("")
    print("  {}3. 重啟容器讓身份生效{}".format(C_YELLOW, C_NC))
    print("     .agv_identity 是啟動時產生的，改完設定必須重新識別：")
    print("       docker compose -f docker-compose.yml restart rosagv")
    print("     或在容器內：")
    print("       source /app/setup.bash && identify_device_manual && manage_agv_launch restart")

    print("")
    print("  {}4. 驗證{}".format(C_YELLOW, C_NC))
    print("     容器內： echo $AGV_NAME $ROS_NAMESPACE $AGV_LAUNCH_PACKAGE")
    print("              ros2 node list | grep {}".format(name))
    print("     宿主機： r agv-name status")
    print("")


# ============================================================================
# CLI
# ============================================================================

def build_parser():
    p = argparse.ArgumentParser(
        prog='agv-name-manager.py',
        description='RosAGV AGV 名稱管理工具 — 只處理 device.yaml 的 agv_name '
                    '與 app/config/agv/{name}_config.yaml。',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
範例:
  %(prog)s status                     檢查本機名稱、參數檔、容器身份快取
  %(prog)s list                       列出所有參數檔及其頂層 key / device_id
  %(prog)s new FORK03                 建立 FORK03 的參數檔
  %(prog)s new FORK03 --template FORK01 --use
  %(prog)s rename FORK01 FORK03       改名（參數檔內容 + 檔名，必要時含 device.yaml）
  %(prog)s use FORK03                 只切換本機身份
  %(prog)s fix                        修正所有參數檔對不上的頂層 key / device_id

處理範圍:
  1. app/config/local/device.yaml       agv_name
  2. app/config/agv/{name}_config.yaml  檔名 + 頂層 key + device_id

  其餘設定檔（hardware_mapping / ct_task_allocation / node_registry /
  hokuyo_dms / web_api_config）屬舊廠 loader-cargo-unloader 命名，不在範圍內。
  資料庫 agv.name 與 PLC DM7600 位於系統外，工具只提示不代勞。
""")

    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--dry-run', action='store_true', help='只顯示變更計畫，不寫檔')
    common.add_argument('--yes', '-y', action='store_true', help='不詢問直接執行')
    common.add_argument('--no-backup', action='store_true', help='不建立 .bak 備份')
    common.add_argument('--force', action='store_true', help='覆蓋既有檔案 / 略過前置檢查')

    sub = p.add_subparsers(dest='command')

    sp = sub.add_parser('status', parents=[common], help='檢查本機名稱與參數檔')
    sp.set_defaults(func=cmd_status)

    sp = sub.add_parser('list', parents=[common], help='列出所有 AGV 參數檔')
    sp.set_defaults(func=cmd_list)

    sp = sub.add_parser('new', parents=[common], help='建立 AGV 參數檔')
    sp.add_argument('name', help='AGV 名稱，例如 FORK03')
    sp.add_argument('--template', default=None,
                    help='以既有參數檔為模板（給名稱，例如 FORK01）')
    sp.add_argument('--type', default=None,
                    help='device_type（預設由名稱去掉尾碼數字並轉大寫）')
    sp.add_argument('--description', default=None, help='description 欄位')
    sp.add_argument('--room', type=int, default=None,
                    help='room_id（不給則不寫入此欄位）')
    sp.add_argument('--plc-ip', default='192.168.2.100', help='PLC IP（預設 192.168.2.100）')
    sp.add_argument('--plc-port', type=int, default=8501, help='PLC Port（預設 8501）')
    sp.add_argument('--max-speed', default='1.5', help='max_speed（預設 1.5）')
    sp.add_argument('--max-payload', default='500', help='max_payload（預設 500）')
    sp.add_argument('--safety-distance', default='0.5', help='safety_distance（預設 0.5）')
    sp.add_argument('--use', action='store_true', help='建立後同時切換本機身份')
    sp.set_defaults(func=cmd_new)

    sp = sub.add_parser('rename', parents=[common], help='改名')
    sp.add_argument('old_name', help='舊名稱')
    sp.add_argument('new_name', help='新名稱')
    sp.set_defaults(func=cmd_rename)

    sp = sub.add_parser('use', parents=[common], help='切換本機 device.yaml 的 agv_name')
    sp.add_argument('name', help='要切換到的 AGV 名稱')
    sp.set_defaults(func=cmd_use)

    sp = sub.add_parser('fix', parents=[common],
                        help='修正參數檔的頂層 key / device_id 使其等於檔名')
    sp.add_argument('name', nargs='?', default=None,
                    help='只修正指定名稱（省略則檢查全部）')
    sp.set_defaults(func=cmd_fix)

    return p


def find_repo_root():
    """從腳本位置往上找專案根目錄（含 app/config 的目錄）。"""
    here = os.path.dirname(os.path.abspath(__file__))
    candidate = os.path.abspath(os.path.join(here, '..', '..'))
    if os.path.isdir(os.path.join(candidate, 'app', 'config')):
        return candidate
    if os.path.isdir('/app/config'):
        return '/'
    return None


def main():
    global REPO_ROOT

    parser = build_parser()
    args = parser.parse_args()

    if not args.command:
        parser.print_help()
        return 0

    REPO_ROOT = find_repo_root()
    if not REPO_ROOT:
        err("找不到專案根目錄（需要有 app/config/）")
        return 1

    return args.func(args)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("")
        sys.exit(130)
