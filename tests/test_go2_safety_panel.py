import os
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtCore import QObject, Qt, pyqtSignal
from PyQt6.QtWidgets import QApplication, QMessageBox


class FakeManager(QObject):
    avoidance_changed = pyqtSignal(str)
    robot_status_changed = pyqtSignal(str, str, str)
    robot_removed = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.robots = {rid: NS(id=rid, name=rid, is_go2=(rid != "G1"), status=state, conn=object())
                       for rid, state in (("A", "connected"), ("B", "connected"), ("G1", "connected"),
                                          ("C", "disconnected"))}
        self.states = {}
        self.set_avoidance = Mock()
        self.refresh_avoidance = Mock()

    def get_robot(self, rid):
        return self.robots.get(rid)

    def avoidance_state(self, rid):
        return self.states.get(rid, NS(requested=None, actual=None, status='disconnected', detail=''))

    def motion_status(self, rid):
        return NS(owner="idle", reason="", generation=0)


class Go2SafetyPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        from go2_safety_panel import Go2SafetyPanel
        self.mgr = FakeManager()
        self.panel = Go2SafetyPanel(self.mgr)
        self.addCleanup(self.panel.close)

    def row_text(self, row):
        table = self.panel.table
        return ' | '.join(table.item(row, i).text() for i in range(table.columnCount()))

    def test_readback_is_per_device_and_selection_does_not_send_commands(self):
        self.mgr.states.update(A=NS(requested=True,actual=True,status='verified',detail=''),
                               B=NS(requested=True,actual=False,status='mismatch',detail=''))
        self.panel.set_selection(['A','B','C','G1'])
        self.assertEqual(self.panel.table.rowCount(), 4)
        self.assertIn('已开启', self.row_text(0))
        self.assertIn('未生效', self.row_text(1))
        self.assertIn('离线', self.row_text(2))
        self.assertIn('不支持', self.row_text(3))
        self.mgr.set_avoidance.assert_not_called()
        self.panel.enable_button.click()
        self.assertEqual([c.args for c in self.mgr.set_avoidance.call_args_list], [('A', True), ('B', True)])

    def test_disable_requires_confirmation_and_invalidated_connections_do_not_receive_it(self):
        self.panel.set_selection(['A','B'])
        with patch.object(QMessageBox,'question',return_value=QMessageBox.StandardButton.No):
            self.panel.disable_button.click()
        self.mgr.set_avoidance.assert_not_called()

        def reconnect(*args):
            self.mgr.robots['A'].conn = object()
            return QMessageBox.StandardButton.Yes
        with patch.object(QMessageBox,'question',side_effect=reconnect):
            self.panel.disable_button.click()
        self.mgr.set_avoidance.assert_called_once_with('B', False)

    def test_late_notification_does_not_replace_current_selection(self):
        self.panel.set_selection(['B'])
        self.mgr.states['A'] = NS(requested=True,actual=True,status='verified',detail='')
        self.mgr.avoidance_changed.emit('A')
        self.assertEqual(self.panel.table.rowCount(), 1)
        self.assertEqual(self.panel.table.item(0,0).text(), 'B')
        self.panel.set_selection(['C','G1'])
        self.assertFalse(self.panel.enable_button.isEnabled())
        self.assertFalse(self.panel.disable_button.isEnabled())

    def test_stop_request_is_not_reported_as_confirmed_stationary(self):
        self.mgr.motion_status = lambda rid:NS(owner='stopping', reason='operator_stop',generation=4)
        self.panel.set_selection(['A'])
        self.assertIn('已请求停止', self.row_text(0))
        self.assertNotIn('已停稳', self.row_text(0))
        self.assertIn("本次停止原因", self.panel.motion_detail.text())
        self.assertNotIn("上次", self.panel.motion_detail.text())

    def test_idle_pair_shows_one_last_stop_and_distinct_read_backs(self):
        reason = "MCP 移动要求所有设备的避障均已确认开启。"
        timeout = "SDK switch request timed out (timeout)"
        self.mgr.motion_status = lambda rid: NS(owner="idle", reason=reason)
        self.mgr.states.update(
            A=NS(requested=False, actual=False, status="verified", detail="", read_at=98.5),
            B=NS(requested=False, actual=None, status="error", detail=timeout))
        with patch("time.monotonic", return_value=100.):
            self.panel.set_selection(["A", "B"])
            self.panel.resize(480, self.panel.sizeHint().height())
            self.app.processEvents()
            table = self.panel.table
            self.assertEqual([table.horizontalHeaderItem(i).text() for i in range(table.columnCount())],
                             ["设备", "当前控制", "避障回读", "上次请求", "回读时间"])
            self.assertEqual(self.row_text(0), "A | 空闲 | 已关闭 | 请求关闭 | 1.5 秒前")
            self.assertEqual(self.row_text(1), "B | 空闲 | 未知（超时） | 请求关闭 | —")
            self.assertEqual(table.item(1, 2).toolTip(), timeout)
            self.assertFalse(table.horizontalScrollBar().isVisible())
            self.assertTrue(self.panel.motion_detail.wordWrap())
            self.assertIn("上次停止原因（A、B）", self.panel.motion_detail.text())
            self.assertEqual(self.panel.motion_detail.text().count(reason), 1)
            self.assertFalse(self.panel.grab().isNull())
        self.mgr.set_avoidance.assert_not_called()
        self.mgr.refresh_avoidance.assert_not_called()

    def test_reason_changes_do_not_leave_an_idle_history_on_active_control(self):
        statuses = {"A": NS(owner="idle", reason="上次失败"), "B": NS(owner="formation", reason="正在等候位姿")}
        self.mgr.motion_status = statuses.__getitem__
        self.panel.set_selection(["A", "B"])
        self.assertIn("上次停止原因（A）", self.panel.motion_detail.text())
        self.assertIn("当前状态（B）", self.panel.motion_detail.text())
        statuses["A"].reason = "更新原因"
        self.panel.refresh()
        self.assertNotIn("上次失败", self.panel.motion_detail.text())
        self.assertIn("更新原因", self.panel.motion_detail.text())
        self.panel.set_selection(["B"])
        self.assertNotIn("更新原因", self.panel.motion_detail.text())
        statuses["B"].reason = ""
        self.panel.refresh()
        self.assertFalse(self.panel.motion_detail.isVisible())
        self.assertEqual(self.panel.motion_detail.text(), "")

    def test_many_stop_reasons_scroll_and_remain_readable(self):
        ids = [f"Go2-with-a-common-prefix-{i}" for i in range(8)]
        for rid in ids:
            self.mgr.robots[rid] = NS(id=rid, name=rid, is_go2=True, status="connected", conn=object())
        self.mgr.motion_status = lambda rid: NS(owner="idle", reason=f"reason {rid[-1]}")
        self.panel.set_selection(ids)
        self.panel.resize(540, self.panel.sizeHint().height())
        self.app.processEvents()
        self.assertEqual(self.panel.table.textElideMode(), Qt.TextElideMode.ElideMiddle)
        self.assertEqual(self.panel.table.item(0, 0).toolTip(), ids[0])
        self.assertIn("reason 7", self.panel.motion_detail.text())
        scroll = self.panel._detail_view.verticalScrollBar()
        self.assertGreater(scroll.maximum(), 0)
        scroll.setValue(scroll.maximum())
        self.panel.set_selection([ids[0]])
        self.app.processEvents()
        self.assertEqual(scroll.value(), 0)
        self.assertNotIn("reason 7", self.panel.motion_detail.text())
        self.mgr.set_avoidance.assert_not_called()

    def test_error_never_uses_requested_value_as_read_back_and_clears_on_recovery(self):
        self.mgr.states["A"] = NS(requested=True, actual=True, status="error",
                                  detail="SDK switch request timed out (timeout)", read_at=10.)
        self.panel.set_selection(["A"])
        table = self.panel.table
        self.assertEqual(table.item(0, 2).text(), "未知（超时）")
        self.assertEqual(table.item(0, 3).text(), "请求开启")
        self.assertEqual(table.item(0, 4).text(), "—")
        for state, detail, expected in (("error", "invalid SDK switch read-back", "未知"),
                                        ("pending", "", "等待读回"), ("verified", "", "已开启")):
            self.mgr.states["A"].status = state
            self.mgr.states["A"].detail = detail
            self.mgr.avoidance_changed.emit("A")
            self.assertEqual(table.item(0, 2).text(), expected)
            self.assertEqual(table.item(0, 2).toolTip(), detail or expected)
        self.mgr.set_avoidance.assert_not_called()
        self.mgr.refresh_avoidance.assert_not_called()

    def test_english_read_back_and_history(self):
        import i18n
        from go2_safety_panel import Go2SafetyPanel
        self.addCleanup(i18n.set_language, i18n.get_language())
        i18n.set_language("en")
        self.mgr.motion_status = lambda rid: NS(owner="idle", reason="MCP 移动要求所有设备的避障均已确认开启。")
        self.mgr.states["A"] = NS(requested=False, actual=None, status="error",
                                  detail="SDK switch request timed out (timeout)")
        self.panel = Go2SafetyPanel(self.mgr)
        self.addCleanup(self.panel.close)
        self.panel.set_selection(["A"])
        self.assertEqual(self.row_text(0), "A | Idle | Unknown (timeout) | Requested off | —")
        self.assertIn("Last stop (A)", self.panel.motion_detail.text())
        self.assertIn("MCP motion", self.panel.motion_detail.text())

    def test_refresh_only_reads_currently_online_go2_devices(self):
        self.panel.set_selection(['A', 'C', 'G1'])
        self.panel.refresh_button.click()
        self.mgr.refresh_avoidance.assert_called_once_with('A')
        self.mgr.set_avoidance.assert_not_called()

    def test_same_transport_reconnect_epoch_invalidates_modal_disable(self):
        self.mgr.states['A'] = NS(requested=True, actual=True, status='verified',
                                 detail='', connection_epoch=1)
        self.panel.set_selection(['A'])

        def reopen(*args):
            self.mgr.states['A'].connection_epoch = 2
            return QMessageBox.StandardButton.Yes

        with patch.object(QMessageBox, 'question', side_effect=reopen):
            self.panel.disable_button.click()
        self.mgr.set_avoidance.assert_not_called()

    def test_readback_age_is_visible_per_device_and_invalid_time_is_not_fabricated(self):
        self.mgr.states.update(A=NS(requested=True,actual=True,status='verified',detail='',read_at=98.5),
                               B=NS(requested=True,actual=False,status='mismatch',detail='',read_at=95.25),
                               C=NS(requested=True,actual=True,status='verified',detail='',read_at=97.))
        with patch("time.monotonic",return_value=100.0):
            self.panel.set_selection(['A','B','C','G1'])
            table=self.panel.table
            age_column = table.columnCount() - 1
            self.assertEqual(table.horizontalHeaderItem(age_column).text(),"回读时间")
            self.assertIn("1.5 秒前",table.item(0,age_column).text())
            self.assertIn("4.8 秒前",table.item(1,age_column).text())
            self.assertIn("98.500",table.item(0,age_column).toolTip())
            self.assertIn("本机单调时钟",table.item(1,age_column).toolTip())
            self.assertEqual(table.item(2,age_column).text(),"—")
            self.assertEqual(table.item(3,age_column).text(),"—")
            self.mgr.states['A'].status="pending"
            self.mgr.avoidance_changed.emit('A')
            self.assertEqual(table.item(0,age_column).text(),"—")
            self.mgr.states['B'].read_at=103.5  # future or from a different timebase
            self.mgr.avoidance_changed.emit('B')
            self.assertEqual(table.item(1,age_column).text(),"—")
        self.mgr.set_avoidance.assert_not_called()
        self.mgr.refresh_avoidance.assert_not_called()
