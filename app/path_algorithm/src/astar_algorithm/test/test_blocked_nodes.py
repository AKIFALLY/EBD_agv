"""
AStarAlgorithm blocked_nodes 功能測試

測試動態節點排除的路徑規劃功能
"""
import pytest
import sys
import os

# 確保可以 import astar_algorithm 模組
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from astar_algorithm.astar_algorithm import AStarAlgorithm


class TestBlockedNodesBackwardCompatibility:
    """向後相容性測試"""

    def test_no_blocked_nodes_parameter(self):
        """不傳入 blocked_nodes 時應維持原有行為"""
        # 使用原有 API（不傳 blocked_nodes）
        astar = AStarAlgorithm(start_node=1, end_node=2)
        assert astar.blocked_nodes == set()
        assert astar.working_graph is astar.graph  # 應該是同一個物件

    def test_empty_blocked_nodes_list(self):
        """空列表應等同於 None"""
        astar = AStarAlgorithm(start_node=1, end_node=2, blocked_nodes=[])
        assert astar.blocked_nodes == set()
        assert astar.working_graph is astar.graph

    def test_none_blocked_nodes(self):
        """明確傳入 None 應等同於不傳"""
        astar = AStarAlgorithm(start_node=1, end_node=2, blocked_nodes=None)
        assert astar.blocked_nodes == set()


class TestBlockedNodesValidation:
    """端點驗證測試"""

    def test_blocked_start_node_raises_error(self):
        """起點在 blocked_nodes 中應拋出 ValueError"""
        with pytest.raises(ValueError, match="起點.*blocked_nodes"):
            AStarAlgorithm(start_node=1, end_node=2, blocked_nodes=[1])

    def test_blocked_end_node_raises_error(self):
        """終點在 blocked_nodes 中應拋出 ValueError"""
        with pytest.raises(ValueError, match="終點.*blocked_nodes"):
            AStarAlgorithm(start_node=1, end_node=2, blocked_nodes=[2])

    def test_invalid_blocked_nodes_ignored(self):
        """不存在的節點 ID 應被忽略"""
        # 使用不存在的節點 ID，應該不會報錯
        astar = AStarAlgorithm(start_node=1, end_node=2, blocked_nodes=[999999])
        # 應該能正常初始化
        assert 999999 in astar.blocked_nodes


class TestBlockedNodesGraphFiltering:
    """圖形過濾測試"""

    def test_working_graph_excludes_blocked_nodes(self):
        """工作圖應排除 blocked_nodes"""
        astar = AStarAlgorithm()  # 無 start/end，只載入圖
        original_nodes = set(astar.graph.nodes())

        if len(original_nodes) < 3:
            pytest.skip("圖中節點數量不足，跳過此測試")

        # 選擇一個存在的中間節點來封鎖
        nodes_list = list(original_nodes)
        blocked_node = nodes_list[len(nodes_list) // 2]

        # 建立新的實例並封鎖該節點
        # 注意：需要選擇不是起點/終點的節點
        start = nodes_list[0]
        end = nodes_list[-1]
        if blocked_node == start or blocked_node == end:
            blocked_node = nodes_list[1]

        astar2 = AStarAlgorithm(
            start_node=start,
            end_node=end,
            blocked_nodes=[blocked_node]
        )

        # 驗證 working_graph 不包含被封鎖的節點
        assert blocked_node not in astar2.working_graph.nodes()
        # 驗證 graph（原圖）仍包含被封鎖的節點
        assert blocked_node in astar2.graph.nodes()


class TestBlockedNodesPathFinding:
    """路徑搜尋測試"""

    def test_path_avoids_blocked_nodes(self):
        """路徑應繞過被封鎖的節點"""
        # 先取得正常路徑
        astar_normal = AStarAlgorithm(start_node=1, end_node=2)
        normal_path = astar_normal.run()

        if normal_path is None or len(normal_path) <= 2:
            pytest.skip("正常路徑太短，無法測試繞行")

        # 封鎖中間節點
        mid_node = normal_path[len(normal_path) // 2]
        astar_blocked = AStarAlgorithm(
            start_node=1,
            end_node=2,
            blocked_nodes=[mid_node]
        )
        blocked_path = astar_blocked.run()

        # 如果有替代路徑，驗證不包含被封鎖的節點
        if blocked_path is not None:
            assert mid_node not in blocked_path
            assert blocked_path[0] == 1
            assert blocked_path[-1] == 2

    def test_no_path_returns_none_with_blocked_nodes(self):
        """有 blocked_nodes 時找不到路徑應返回 None"""
        astar = AStarAlgorithm()
        all_nodes = list(astar.graph.nodes())

        if len(all_nodes) < 3:
            pytest.skip("圖中節點數量不足")

        start = all_nodes[0]
        end = all_nodes[-1]

        # 封鎖除了起點和終點以外的所有節點
        blocked = [n for n in all_nodes if n != start and n != end]

        astar2 = AStarAlgorithm(
            start_node=start,
            end_node=end,
            blocked_nodes=blocked
        )
        result = astar2.run()

        # 如果起點和終點不直接相連，應該返回 None
        if not astar.graph.has_edge(start, end):
            assert result is None

    def test_no_path_raises_error_without_blocked_nodes(self):
        """沒有 blocked_nodes 時找不到路徑應拋出 ValueError"""
        # 這個測試需要找到一對不連通的節點
        # 如果所有節點都連通，這個測試會被跳過
        astar = AStarAlgorithm()

        # 嘗試找一個不存在的終點
        # 由於 _validate_endpoints 會檢查，需要用其他方式測試
        # 這裡我們跳過此測試，因為 _validate_endpoints 會先檢查節點是否存在
        pytest.skip("需要特殊的不連通圖來測試此場景")


class TestBlockedNodesWithDifferentInputTypes:
    """不同輸入類型測試"""

    def test_blocked_nodes_as_list(self):
        """blocked_nodes 可以是 list"""
        astar = AStarAlgorithm()
        nodes = list(astar.graph.nodes())
        if len(nodes) < 3:
            pytest.skip("節點數量不足")

        start, end = nodes[0], nodes[-1]
        blocked_list = [nodes[1]]

        astar2 = AStarAlgorithm(
            start_node=start,
            end_node=end,
            blocked_nodes=blocked_list
        )
        assert nodes[1] in astar2.blocked_nodes

    def test_blocked_nodes_as_set(self):
        """blocked_nodes 可以是 set"""
        astar = AStarAlgorithm()
        nodes = list(astar.graph.nodes())
        if len(nodes) < 3:
            pytest.skip("節點數量不足")

        start, end = nodes[0], nodes[-1]
        blocked_set = {nodes[1]}

        astar2 = AStarAlgorithm(
            start_node=start,
            end_node=end,
            blocked_nodes=blocked_set
        )
        assert nodes[1] in astar2.blocked_nodes

    def test_blocked_nodes_as_tuple(self):
        """blocked_nodes 可以是 tuple"""
        astar = AStarAlgorithm()
        nodes = list(astar.graph.nodes())
        if len(nodes) < 3:
            pytest.skip("節點數量不足")

        start, end = nodes[0], nodes[-1]
        blocked_tuple = (nodes[1],)

        astar2 = AStarAlgorithm(
            start_node=start,
            end_node=end,
            blocked_nodes=blocked_tuple
        )
        assert nodes[1] in astar2.blocked_nodes


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
