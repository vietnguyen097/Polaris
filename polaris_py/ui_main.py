"""PySide6 2D PCB Viewer, Guide-Path Tool, and Polaris Autorouter Main Window."""

from __future__ import annotations

import sys
from pathlib import Path

from PySide6.QtCore import QPointF, QRectF, Qt, QThread, QTimer, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGraphicsEllipseItem,
    QGraphicsItem,
    QGraphicsLineItem,
    QGraphicsPathItem,
    QGraphicsRectItem,
    QGraphicsScene,
    QGraphicsSimpleTextItem,
    QGraphicsView,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QSplitter,
    QStatusBar,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from polaris_py.clustering import apply_placement_to_board
from polaris_py.inference import InferenceEngine
from polaris_py.ipc2152 import calculate_ipc2152_width
from polaris_py.models import BoardData, NetCategory, NetInfo, SegmentInfo, ViaInfo, ViaPolicy
from polaris_py.parser import export_routes_to_kicad_pcb, load_kicad_pcb
from polaris_py.paths import get_data_file
from polaris_py.router_bridge import (
    DIY_MIN_WIDTH_MM,
    PlacementSummary,
    RoutingSummary,
    STANDARD_MIN_WIDTH_MM,
    UnroutedNetDiagnostic,
    run_rust_auto_placer,
    run_rust_autorouter,
)

CATEGORY_COLORS: dict[NetCategory, str] = {
    NetCategory.HIGH_CURRENT: "#FF5722",
    NetCategory.POWER: "#F44336",
    NetCategory.GROUND: "#26A69A",
    NetCategory.DIFF_PAIR: "#E040FB",
    NetCategory.DATA_BUS: "#00E5FF",
    NetCategory.PHYSICAL_BUS: "#00B0FF",
    NetCategory.PROTOCOL_SPI: "#4CAF50",
    NetCategory.PROTOCOL_I2C: "#8BC34A",
    NetCategory.PROTOCOL_UART: "#CDDC39",
    NetCategory.LOGIC_CONTROL: "#448AFF",
    NetCategory.SIGNAL: "#90A4AE",
}


class RouterWorker(QThread):
    finished_routing = Signal(object, object)
    failed_routing = Signal(str)
    placement_unfit = Signal(str)

    def __init__(
        self,
        board: BoardData,
        guide_paths: dict[str, list[tuple[float, float]]],
        grid_step_mm: float = 0.25,
        auto_place: bool = False,
        place_only: bool = False,
        seed: int = 1,
        layer_mode: str = "two_layer",
        locked_refs: set[str] | None = None,
        diy_mode: bool = False,
        min_trace_width_mm: float = STANDARD_MIN_WIDTH_MM,
        route_gnd: bool = True,
    ) -> None:
        super().__init__()
        self.board = board
        self.guide_paths = guide_paths
        self.grid_step_mm = grid_step_mm
        self.auto_place = auto_place
        self.place_only = place_only
        self.seed = seed
        self.layer_mode = layer_mode
        self.locked_refs = set(locked_refs) if locked_refs else None
        self.diy_mode = diy_mode
        self.min_trace_width_mm = min_trace_width_mm
        self.route_gnd = route_gnd

    def run(self) -> None:
        try:
            moved: dict[str, tuple[float, float, float]] | None = None
            if self.auto_place or self.place_only:
                place_res: PlacementSummary = run_rust_auto_placer(
                    self.board, locked_refs=self.locked_refs, seed=self.seed
                )
                if not place_res.fits:
                    self.placement_unfit.emit(
                        place_res.error_message
                        or "Không thể sắp xếp vừa các linh kiện trong Edge.Cuts."
                    )
                    return
                moved = apply_placement_to_board(
                    self.board, place_res.clusters, place_res.placements
                )
                if self.place_only:
                    self.finished_routing.emit(None, moved)
                    return

            summary = run_rust_autorouter(
                self.board,
                guide_paths=self.guide_paths,
                grid_step_mm=self.grid_step_mm,
                layer_mode=self.layer_mode,
                diy_mode=self.diy_mode,
                min_trace_width_mm=self.min_trace_width_mm,
                route_gnd=self.route_gnd,
            )
            self.finished_routing.emit(summary, moved)
        except Exception as exc:
            self.failed_routing.emit(str(exc))


class PcbGraphicsView(QGraphicsView):
    pad_clicked = Signal(int)
    footprint_lock_toggled = Signal(str)
    guide_finished = Signal(list)

    def __init__(self, scene: QGraphicsScene) -> None:
        super().__init__(scene)
        self.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        self.setDragMode(QGraphicsView.DragMode.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setBackgroundBrush(QBrush(QColor("#14171C")))
        self.drawing_guide = False
        self._guide_points: list[tuple[float, float]] = []
        self._preview_items: list[QGraphicsItem] = []

    def set_guide_mode(self, enabled: bool) -> None:
        self.drawing_guide = enabled
        self._guide_points.clear()
        self._clear_preview()
        if enabled:
            self.setDragMode(QGraphicsView.DragMode.NoDrag)
            self.setCursor(Qt.CursorShape.CrossCursor)
        else:
            self.setDragMode(QGraphicsView.DragMode.ScrollHandDrag)
            self.unsetCursor()

    def _clear_preview(self) -> None:
        for item in self._preview_items:
            self.scene().removeItem(item)
        self._preview_items.clear()

    def wheelEvent(self, event) -> None:
        factor = 1.18 if event.angleDelta().y() > 0 else 1.0 / 1.18
        self.scale(factor, factor)

    def mousePressEvent(self, event) -> None:
        if self.drawing_guide:
            scene_pos = self.mapToScene(event.pos())
            if event.button() == Qt.MouseButton.LeftButton:
                self._guide_points.append((round(scene_pos.x(), 3), round(scene_pos.y(), 3)))
                if len(self._guide_points) >= 2:
                    p1 = self._guide_points[-2]
                    p2 = self._guide_points[-1]
                    pen = QPen(QColor("#FFD600"), 0.35, Qt.PenStyle.DashLine)
                    line = self.scene().addLine(p1[0], p1[1], p2[0], p2[1], pen)
                    line.setZValue(50)
                    self._preview_items.append(line)
                return
            elif event.button() == Qt.MouseButton.RightButton:
                if len(self._guide_points) >= 2:
                    pts = list(self._guide_points)
                    self._guide_points.clear()
                    self.guide_finished.emit(pts)
                else:
                    self._guide_points.clear()
                    self._clear_preview()
                return

        item = self.itemAt(event.pos())
        if item is not None:
            if event.button() == Qt.MouseButton.RightButton:
                fp_ref = item.data(1)
                if isinstance(fp_ref, str) and fp_ref:
                    self.footprint_lock_toggled.emit(fp_ref)
                    return
            net_id = item.data(0)
            if isinstance(net_id, int) and net_id > 0:
                self.pad_clicked.emit(net_id)
        super().mousePressEvent(event)

    def mouseDoubleClickEvent(self, event) -> None:
        if self.drawing_guide and len(self._guide_points) >= 2:
            pts = list(self._guide_points)
            self._guide_points.clear()
            self.guide_finished.emit(pts)
            return
        super().mouseDoubleClickEvent(event)


class PolarisMainWindow(QMainWindow):
    def __init__(self, initial_pcb: str | None = None, from_kicad: bool = False) -> None:
        super().__init__()
        self.setWindowTitle("Polaris v1.0 — KiCad Structured & Topology-Aware Autorouter")
        self.resize(1380, 860)
        self.from_kicad = from_kicad

        self.engine = InferenceEngine(
            get_data_file("ic_driver_db.json"),
            get_data_file("motor_presets.json"),
        )
        self.board: BoardData | None = None
        self.routed_segments: list[SegmentInfo] = []
        self.routed_vias: list[ViaInfo] = []
        self.unrouted_nets: list[UnroutedNetDiagnostic] = []
        self.locked_refs: set[str] = set()
        self.footprint_moves: dict[str, tuple[float, float, float]] = {}
        self.guide_paths: dict[str, list[tuple[float, float]]] = {}
        self._place_seed = 1
        self._selected_net_id: int | None = None
        self._worker: RouterWorker | None = None
        self._updating_ui = False
        self._width_manually_edited = False
        self._busy_seconds = 0
        self._busy_base_msg = ""
        self._busy_timer = QTimer(self)
        self._busy_timer.setInterval(1000)
        self._busy_timer.timeout.connect(self._on_busy_tick)

        self._build_ui()
        self._apply_dark_theme()

        if initial_pcb and Path(initial_pcb).exists():
            self.load_board(initial_pcb)

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root_layout = QVBoxLayout(central)
        root_layout.setContentsMargins(8, 8, 8, 8)
        root_layout.setSpacing(6)

        # Top Toolbar (2 clean rows)
        toolbar_row1 = QHBoxLayout()
        self.btn_open = QPushButton("Open .kicad_pcb")
        self.btn_open.clicked.connect(self._on_open_clicked)

        self.combo_mode = QComboBox()
        self.combo_mode.addItems([
            "1. Chỉ đi dây (Route Only)",
            "2. Sắp xếp trong Edge.Cuts & Đi dây",
        ])

        self.btn_place_preview = QPushButton("Auto-Place / Re-roll")
        self.btn_place_preview.clicked.connect(self._on_place_preview_clicked)

        self.btn_route = QPushButton("Run Polaris")
        self.btn_route.setStyleSheet("background-color: #1976D2; font-weight: bold; padding: 6px 14px;")
        self.btn_route.clicked.connect(self._on_route_clicked)

        self.btn_export = QPushButton("Save & Export to KiCad" if self.from_kicad else "Export .kicad_pcb")
        self.btn_export.setStyleSheet("background-color: #2E7D32; font-weight: bold; padding: 6px 14px;")
        self.btn_export.clicked.connect(self._on_export_clicked)

        for w in (
            self.btn_open,
            self.combo_mode,
            self.btn_place_preview,
            self.btn_route,
            self.btn_export,
        ):
            toolbar_row1.addWidget(w)
        toolbar_row1.addStretch()
        root_layout.addLayout(toolbar_row1)

        toolbar_row2 = QHBoxLayout()
        self.combo_layer_mode = QComboBox()
        self.combo_layer_mode.addItem("2 Lớp (F.Cu + B.Cu)", "two_layer")
        self.combo_layer_mode.addItem("1 Lớp (Chỉ F.Cu)", "single_f")
        self.combo_layer_mode.addItem("1 Lớp (Chỉ B.Cu)", "single_b")

        self.chk_diy = QCheckBox("Mạch DIY")
        self.chk_diy.setChecked(False)
        self.chk_diy.setToolTip(
            "Khi bật Mạch DIY, độ rộng đường mạch tối thiểu tự động đặt là 0.50 mm.\n"
            "Khi tắt (mạch thường / đặt nhà máy), độ rộng tối thiểu là 0.20 mm."
        )

        self.chk_route_gnd = QCheckBox("Đi dây GND")
        self.chk_route_gnd.setChecked(True)
        self.chk_route_gnd.setToolTip(
            "Khi bật: đi dây các net GND/VSS/0V (ưu tiên thấp nhất, sau tất cả các dây khác).\n"
            "Khi tắt: bỏ qua không đi dây GND (dùng khi mạch sẽ phủ đồng GND Copper Pour)."
        )

        self.lbl_min_width = QLabel("Đường mạch min:")
        self.spin_min_width = QDoubleSpinBox()
        self.spin_min_width.setDecimals(2)
        self.spin_min_width.setSingleStep(0.05)
        self.spin_min_width.setRange(STANDARD_MIN_WIDTH_MM, 5.00)
        self.spin_min_width.setValue(STANDARD_MIN_WIDTH_MM)
        self.spin_min_width.setSuffix(" mm")
        self.spin_min_width.setToolTip(
            "Độ rộng đường mạch tối thiểu cho các net tín hiệu (mặc định 0.20 mm; Mạch DIY tối thiểu 0.50 mm)."
        )

        self.spin_grid = QDoubleSpinBox()
        self.spin_grid.setRange(0.10, 1.00)
        self.spin_grid.setSingleStep(0.05)
        self.spin_grid.setValue(0.25)
        self.spin_grid.setSuffix(" mm grid")

        self.combo_copper = QComboBox()
        self.combo_copper.addItems(["1.0 oz Copper", "2.0 oz Copper", "0.5 oz Copper"])
        self.combo_copper.currentIndexChanged.connect(self._on_copper_changed)

        self.btn_guide = QPushButton("Draw Guide Path")
        self.btn_guide.setCheckable(True)
        self.btn_guide.toggled.connect(self._on_guide_toggled)

        self.btn_clear_guides = QPushButton("Clear Guides")
        self.btn_clear_guides.clicked.connect(self._on_clear_guides)

        for w in (
            self.combo_layer_mode,
            self.chk_diy,
            self.chk_route_gnd,
            self.lbl_min_width,
            self.spin_min_width,
            self.spin_grid,
            self.combo_copper,
            self.btn_guide,
            self.btn_clear_guides,
        ):
            toolbar_row2.addWidget(w)
        toolbar_row2.addStretch()
        root_layout.addLayout(toolbar_row2)

        self.combo_layer_mode.currentIndexChanged.connect(self._on_layer_mode_changed)
        self.chk_diy.toggled.connect(self._on_diy_toggled)
        self.chk_route_gnd.toggled.connect(self._on_route_gnd_toggled)
        self.spin_min_width.valueChanged.connect(self._on_min_width_changed)

        # Running Status Banner (slim bar shown while Rust core is working)
        self.busy_banner = QWidget()
        self.busy_banner.setFixedHeight(26)
        self.busy_banner.setStyleSheet(
            "background-color: #162436; border: 1px solid #1976D2; border-radius: 3px;"
        )
        busy_layout = QHBoxLayout(self.busy_banner)
        busy_layout.setContentsMargins(8, 2, 8, 2)
        busy_layout.setSpacing(8)
        self.lbl_busy = QLabel("⏳ Polaris đang chạy...")
        self.lbl_busy.setStyleSheet("font-weight: bold; font-size: 11px; color: #64B5F6; border: none;")
        self.progress_busy = QProgressBar()
        self.progress_busy.setRange(0, 0)
        self.progress_busy.setFixedWidth(180)
        self.progress_busy.setFixedHeight(8)
        self.progress_busy.setTextVisible(False)
        busy_layout.addWidget(self.lbl_busy)
        busy_layout.addStretch()
        busy_layout.addWidget(self.progress_busy)
        self.busy_banner.setVisible(False)
        root_layout.addWidget(self.busy_banner)

        # Main Splitter: 2D Canvas + Net Inspector
        splitter = QSplitter(Qt.Orientation.Horizontal)

        self.scene = QGraphicsScene()
        self.view = PcbGraphicsView(self.scene)
        self.view.pad_clicked.connect(self._select_net_by_id)
        self.view.footprint_lock_toggled.connect(self._on_toggle_footprint_lock)
        self.view.guide_finished.connect(self._on_guide_finished)
        splitter.addWidget(self.view)

        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(4, 0, 0, 0)

        self.search_box = QLineEdit()
        self.search_box.setPlaceholderText("Filter nets (e.g. DRV8825, STEP, MOT, SPI)...")
        self.search_box.textChanged.connect(self._populate_net_table)
        right_layout.addWidget(self.search_box)

        self.net_table = QTableWidget(0, 5)
        self.net_table.setHorizontalHeaderLabels(["Net", "Category", "Width", "Current", "Inference Reason"])
        self.net_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.net_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        self.net_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        self.net_table.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeMode.ResizeToContents)
        self.net_table.horizontalHeader().setSectionResizeMode(4, QHeaderView.ResizeMode.Stretch)
        self.net_table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.net_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.net_table.itemSelectionChanged.connect(self._on_table_selection_changed)
        right_layout.addWidget(self.net_table, stretch=3)

        # Tier 4 Manual Override Box
        override_box = QGroupBox("Tier 4: Net Override & IPC-2152 Calculator")
        form = QFormLayout(override_box)

        self.lbl_selected_net = QLabel("None")
        self.combo_category = QComboBox()
        for cat in NetCategory:
            self.combo_category.addItem(cat.value, cat)

        self.combo_preset = QComboBox()
        self.combo_preset.addItem("-- Custom / None --", None)
        for name in sorted(self.engine.motor_presets.keys()):
            self.combo_preset.addItem(name, name)

        self.spin_current = QDoubleSpinBox()
        self.spin_current.setRange(0.0, 50.0)
        self.spin_current.setSingleStep(0.1)
        self.spin_current.setSuffix(" A")

        self.spin_dt = QDoubleSpinBox()
        self.spin_dt.setRange(5.0, 60.0)
        self.spin_dt.setSingleStep(5.0)
        self.spin_dt.setValue(10.0)
        self.spin_dt.setSuffix(" °C")

        self.spin_track_width = QDoubleSpinBox()
        self.spin_track_width.setDecimals(2)
        self.spin_track_width.setSingleStep(0.05)
        self.spin_track_width.setRange(STANDARD_MIN_WIDTH_MM, 5.00)
        self.spin_track_width.setValue(STANDARD_MIN_WIDTH_MM)
        self.spin_track_width.setSuffix(" mm")

        self.combo_via_policy = QComboBox()
        self.combo_via_policy.addItem("Auto", ViaPolicy.AUTO)
        self.combo_via_policy.addItem("Ít via (Ưu tiên cao)", ViaPolicy.MINIMAL)
        self.combo_via_policy.addItem("Cân bằng", ViaPolicy.BALANCED)
        self.combo_via_policy.addItem("Nhiều via (Ưu tiên thấp)", ViaPolicy.FLEXIBLE)

        self.edit_length_group = QLineEdit()
        self.edit_length_group.setPlaceholderText("e.g. DIFF:USB or BUS:D (empty = none)")

        self.btn_apply_override = QPushButton("Apply Override")
        self.btn_apply_override.clicked.connect(self._on_apply_override)

        self.spin_track_width.valueChanged.connect(self._on_tier4_width_edited)
        self.combo_preset.currentIndexChanged.connect(self._on_tier4_ipc_changed)
        self.spin_current.valueChanged.connect(self._on_tier4_ipc_changed)
        self.spin_dt.valueChanged.connect(self._on_tier4_ipc_changed)

        form.addRow("Selected Net:", self.lbl_selected_net)
        form.addRow("Category:", self.combo_category)
        form.addRow("Motor/Load Preset:", self.combo_preset)
        form.addRow("Load Current (I):", self.spin_current)
        form.addRow("Temp Rise (ΔT):", self.spin_dt)
        form.addRow("Track Width:", self.spin_track_width)
        form.addRow("Via & Priority:", self.combo_via_policy)
        form.addRow("Length Match Group:", self.edit_length_group)
        form.addRow(self.btn_apply_override)

        right_layout.addWidget(override_box, stretch=1)
        splitter.addWidget(right_panel)
        splitter.setSizes([820, 540])

        root_layout.addWidget(splitter)
        self.setStatusBar(QStatusBar())
        self.statusBar().showMessage("Ready. Open a .kicad_pcb file to begin.")

    def _apply_dark_theme(self) -> None:
        self.setStyleSheet(
            """
            QMainWindow, QWidget { background-color: #1E222A; color: #E6EDF3; font-family: Segoe UI; font-size: 12px; }
            QPushButton { background-color: #2D333B; border: 1px solid #444C56; border-radius: 4px; padding: 5px 10px; }
            QPushButton:hover { background-color: #373E47; }
            QPushButton:checked { background-color: #D97706; border-color: #F59E0B; }
            QLineEdit, QComboBox, QDoubleSpinBox, QTableWidget {
                background-color: #161B22; border: 1px solid #30363D; border-radius: 4px; padding: 3px;
            }
            QHeaderView::section { background-color: #21262D; border: 1px solid #30363D; padding: 4px; }
            QGroupBox { border: 1px solid #30363D; border-radius: 5px; margin-top: 8px; padding-top: 10px; font-weight: bold; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
            """
        )

    def _min_trace_width_mm(self) -> float:
        return round(self.spin_min_width.value(), 3)

    def _on_layer_mode_changed(self) -> None:
        mode = self.combo_layer_mode.currentData() or "two_layer"
        is_single = mode in ("single_f", "single_b")
        if self.chk_diy.isChecked() != is_single:
            self.chk_diy.setChecked(is_single)

    def _on_diy_toggled(self, checked: bool) -> None:
        target_min = DIY_MIN_WIDTH_MM if checked else STANDARD_MIN_WIDTH_MM
        self.spin_min_width.blockSignals(True)
        self.spin_min_width.setRange(target_min, 5.00)
        self.spin_min_width.setValue(target_min)
        self.spin_min_width.blockSignals(False)
        self.spin_track_width.setMinimum(target_min)
        self._on_min_width_changed()
        if checked:
            self.statusBar().showMessage("Đã bật chế độ Mạch DIY: đường mạch tối thiểu tự động đặt 0.50 mm.")
        else:
            self.statusBar().showMessage("Đã tắt chế độ Mạch DIY: đường mạch tối thiểu 0.20 mm.")

    def _on_route_gnd_toggled(self, checked: bool) -> None:
        if checked:
            self.statusBar().showMessage(
                "Đã bật đi dây GND (ưu tiên thấp nhất, nhường đường cho các dây khác)."
            )
        else:
            self.statusBar().showMessage(
                "Đã tắt đi dây GND (bỏ qua GND để phủ đồng Copper Pour sau)."
            )

    def _on_min_width_changed(self) -> None:
        min_w = self._min_trace_width_mm()
        self.spin_track_width.setMinimum(min_w)
        if self.board:
            self.engine.recalculate_widths(
                self.board,
                copper_oz=self._copper_oz(),
                min_width_mm=min_w,
            )
            self._populate_net_table()
            if self._selected_net_id in self.board.nets:
                self._updating_ui = True
                self.spin_track_width.setValue(self.board.nets[self._selected_net_id].track_width_mm)
                self._updating_ui = False

    def _on_tier4_width_edited(self) -> None:
        if not self._updating_ui:
            self._width_manually_edited = True

    def _on_tier4_ipc_changed(self) -> None:
        if self._updating_ui or not self.board or self._selected_net_id is None:
            return
        preset = self.combo_preset.currentData()
        if preset and preset in self.engine.motor_presets:
            p = self.engine.motor_presets[preset]
            current_a = float(p["typical_current_a"])
            delta_t = float(p["delta_t_c"])
        else:
            current_a = self.spin_current.value()
            delta_t = self.spin_dt.value()
        net = self.board.nets.get(self._selected_net_id)
        min_pad = self.engine._min_pad_dimension(net.pads) if net else None
        res = calculate_ipc2152_width(
            current_a=current_a,
            delta_t_c=delta_t,
            copper_oz=self._copper_oz(),
            min_width_mm=self._min_trace_width_mm(),
            max_pad_width_mm=min_pad,
        )
        self._updating_ui = True
        self.spin_track_width.setValue(res.width_mm)
        self._width_manually_edited = False
        self._updating_ui = False

    def _copper_oz(self) -> float:
        text = self.combo_copper.currentText()
        if "2.0" in text:
            return 2.0
        if "0.5" in text:
            return 0.5
        return 1.0

    def _on_open_clicked(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Open KiCad PCB", "", "KiCad PCB (*.kicad_pcb)")
        if path:
            self.load_board(path)

    def load_board(self, path: str) -> None:
        try:
            self.board = load_kicad_pcb(path)
            self.routed_segments.clear()
            self.routed_vias.clear()
            self.unrouted_nets.clear()
            self.locked_refs = {fp.ref for fp in self.board.footprints if fp.locked and fp.ref}
            self.footprint_moves.clear()
            self.guide_paths.clear()
            self.engine.classify_board(
                self.board,
                copper_oz=self._copper_oz(),
                min_width_mm=self._min_trace_width_mm(),
            )
            self._populate_net_table()
            self._render_board()
            self.view.fitInView(self.scene.itemsBoundingRect(), Qt.AspectRatioMode.KeepAspectRatio)
            net_count = sum(1 for n in self.board.nets.values() if n.net_id > 0 and len(n.pads) >= 2)
            self.statusBar().showMessage(
                f"Loaded {Path(path).name} | {len(self.board.footprints)} footprints | {net_count} routable nets"
            )
        except Exception as exc:
            QMessageBox.critical(self, "Load Error", f"Failed to load .kicad_pcb:\n{exc}")

    def _on_copper_changed(self) -> None:
        if self.board:
            self.engine.recalculate_widths(
                self.board,
                copper_oz=self._copper_oz(),
                min_width_mm=self._min_trace_width_mm(),
            )
            self._populate_net_table()

    def _populate_net_table(self) -> None:
        if not self.board:
            return
        query = self.search_box.text().strip().lower()
        nets = [n for n in self.board.nets.values() if n.net_id > 0 and n.name]
        if query:
            nets = [
                n for n in nets
                if query in n.name.lower() or query in n.category.value.lower() or query in n.reason.lower()
            ]
        nets.sort(key=lambda n: (n.category.value, n.name))

        failed_ids = {u.net_id for u in self.unrouted_nets}
        self.net_table.setRowCount(len(nets))
        for row, net in enumerate(nets):
            color = QColor("#EF4444") if net.net_id in failed_ids else QColor(CATEGORY_COLORS.get(net.category, "#90A4AE"))
            item_name = QTableWidgetItem(f"⚠ {net.name}" if net.net_id in failed_ids else net.name)
            item_name.setData(Qt.ItemDataRole.UserRole, net.net_id)
            if net.net_id in failed_ids:
                item_name.setForeground(QBrush(QColor("#EF4444")))
            item_cat = QTableWidgetItem(net.category.value)
            item_cat.setForeground(QBrush(color))
            w_str = f"{net.track_width_mm:.2f} mm"
            if net.neck_down_width_mm:
                w_str += f" (nd {net.neck_down_width_mm:.2f})"
            item_w = QTableWidgetItem(w_str)
            item_i = QTableWidgetItem(f"{net.current_a:.2f} A" if net.current_a > 0 else "-")
            item_r = QTableWidgetItem(net.reason)

            self.net_table.setItem(row, 0, item_name)
            self.net_table.setItem(row, 1, item_cat)
            self.net_table.setItem(row, 2, item_w)
            self.net_table.setItem(row, 3, item_i)
            self.net_table.setItem(row, 4, item_r)

    def _on_table_selection_changed(self) -> None:
        rows = self.net_table.selectionModel().selectedRows()
        if not rows or not self.board:
            return
        net_id = self.net_table.item(rows[0].row(), 0).data(Qt.ItemDataRole.UserRole)
        self._select_net_by_id(net_id, from_table=True)

    def _select_net_by_id(self, net_id: int, from_table: bool = False) -> None:
        if not self.board or net_id not in self.board.nets:
            return
        self._selected_net_id = net_id
        net = self.board.nets[net_id]
        self._updating_ui = True
        self.lbl_selected_net.setText(f"{net.name} (bus: {net.bus_group or 'none'})")
        idx = self.combo_category.findData(net.category)
        if idx >= 0:
            self.combo_category.setCurrentIndex(idx)
        p_idx = self.combo_preset.findData(net.preset_name)
        self.combo_preset.setCurrentIndex(p_idx if p_idx >= 0 else 0)
        self.spin_current.setValue(net.current_a)
        self.spin_dt.setValue(net.delta_t_c)
        self.spin_track_width.setValue(net.track_width_mm)
        vp_idx = self.combo_via_policy.findData(net.via_policy)
        self.combo_via_policy.setCurrentIndex(vp_idx if vp_idx >= 0 else 0)
        self.edit_length_group.setText(net.length_match_group or "")
        self._width_manually_edited = False
        self._updating_ui = False

        if not from_table:
            for row in range(self.net_table.rowCount()):
                if self.net_table.item(row, 0).data(Qt.ItemDataRole.UserRole) == net_id:
                    self.net_table.selectRow(row)
                    break

    def _on_apply_override(self) -> None:
        if not self.board or self._selected_net_id is None:
            return
        net = self.board.nets[self._selected_net_id]
        cat = self.combo_category.currentData()
        preset = self.combo_preset.currentData()
        via_policy = self.combo_via_policy.currentData()
        length_group = self.edit_length_group.text()
        self.engine.apply_manual_override(
            net,
            category=cat,
            preset_name=preset,
            current_a=self.spin_current.value() if (preset is None and not self._width_manually_edited) else None,
            delta_t_c=self.spin_dt.value() if (preset is None and not self._width_manually_edited) else None,
            copper_oz=self._copper_oz(),
            via_policy=via_policy,
            length_match_group=length_group,
            track_width_mm=self.spin_track_width.value() if self._width_manually_edited else None,
            min_width_mm=self._min_trace_width_mm(),
        )
        self._updating_ui = True
        self.spin_track_width.setValue(net.track_width_mm)
        self._width_manually_edited = False
        self._updating_ui = False
        self._populate_net_table()
        self._render_board()
        self.statusBar().showMessage(
            f"Updated {net.name}: {net.category.value}, width={net.track_width_mm:.2f} mm"
        )

    def _on_guide_toggled(self, checked: bool) -> None:
        self.view.set_guide_mode(checked)
        if checked:
            self.statusBar().showMessage(
                "Guide-Path Mode: Left-click to add points, Right-click or Double-click to finish."
            )

    def _on_guide_finished(self, pts: list[tuple[float, float]]) -> None:
        self.btn_guide.setChecked(False)
        if not self.board or self._selected_net_id is None:
            QMessageBox.information(self, "Guide Path", "Select a net or bus in the table first, then draw its Guide Path.")
            self._render_board()
            return
        net = self.board.nets[self._selected_net_id]
        key = net.bus_group or net.name
        self.guide_paths[key] = pts
        self._render_board()
        self.statusBar().showMessage(f"Saved Guide Path for '{key}' ({len(pts)} points).")

    def _on_toggle_footprint_lock(self, ref: str) -> None:
        if ref in self.locked_refs:
            self.locked_refs.remove(ref)
            self.statusBar().showMessage(f"Unlocked footprint {ref} for Auto-Place.")
        else:
            self.locked_refs.add(ref)
            self.statusBar().showMessage(f"Locked footprint {ref} (fixed during Auto-Place).")
        self._render_board()

    def _on_clear_guides(self) -> None:
        self.guide_paths.clear()
        self._render_board()
        self.statusBar().showMessage("Cleared all Guide Paths.")

    def _render_board(self) -> None:
        self.scene.clear()
        if not self.board:
            return

        # 1. Board Outline
        outline_pen = QPen(QColor("#EAB308"), 0.25)
        for edge in self.board.outline:
            self.scene.addLine(edge.x1, edge.y1, edge.x2, edge.y2, outline_pen)

        # 2. Existing segments
        for seg in self.board.segments:
            color = QColor("#8B5CF6") if seg.layer == "B.Cu" else QColor("#64748B")
            pen = QPen(color, max(seg.width, 0.12), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
            self.scene.addLine(seg.x1, seg.y1, seg.x2, seg.y2, pen)

        # 3. Newly routed segments
        for seg in self.routed_segments:
            net = self.board.nets.get(seg.net_id)
            if seg.layer == "B.Cu":
                color = QColor("#38BDF8")
            elif net:
                color = QColor(CATEGORY_COLORS.get(net.category, "#22C55E"))
            else:
                color = QColor("#22C55E")
            pen = QPen(color, max(seg.width, 0.15), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
            item = self.scene.addLine(seg.x1, seg.y1, seg.x2, seg.y2, pen)
            item.setZValue(5)

        # 4. Vias
        for via in [*self.board.vias, *self.routed_vias]:
            r = via.size * 0.5
            el = self.scene.addEllipse(
                via.x - r, via.y - r, via.size, via.size,
                QPen(QColor("#FACC15"), 0.08), QBrush(QColor("#CA8A04"))
            )
            el.setZValue(10)

        # 5. Pads & Footprint Refs
        font = QFont("Segoe UI", 1)
        font.setPointSizeF(1.2)
        for fp in self.board.footprints:
            is_locked = fp.ref in self.locked_refs or fp.locked
            lock_badge = " 🔒" if is_locked else ""
            lbl = self.scene.addSimpleText(f"{fp.ref} ({fp.value}){lock_badge}", font)
            lbl.setBrush(QBrush(QColor("#FBBF24") if is_locked else QBrush(QColor("#94A3B8")).color()))
            lbl.setPos(fp.x, fp.y - 2.0)
            lbl.setZValue(15)

            for pad in fp.pads:
                net = self.board.nets.get(pad.net_id)
                c_hex = CATEGORY_COLORS.get(net.category, "#64748B") if net else "#475569"
                rect = self.scene.addRect(
                    pad.x - pad.width * 0.5,
                    pad.y - pad.height * 0.5,
                    pad.width,
                    pad.height,
                    QPen(QColor("#E2E8F0"), 0.05),
                    QBrush(QColor(c_hex)),
                )
                rect.setData(0, pad.net_id)
                rect.setData(1, fp.ref)
                rect.setToolTip(f"{fp.ref}.{pad.pad_number} | Net: {pad.net_name} (Right-click pad to lock/unlock {fp.ref})")
                rect.setZValue(20)

        # 6. Guide Paths
        guide_pen = QPen(QColor("#FFD600"), 0.3, Qt.PenStyle.DashLine)
        for pts in self.guide_paths.values():
            for i in range(len(pts) - 1):
                line = self.scene.addLine(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], guide_pen)
                line.setZValue(30)

        # 7. Unrouted Jam Markers
        jam_pen = QPen(QColor("#EF4444"), 0.22, Qt.PenStyle.DashLine)
        x_pen = QPen(QColor("#EF4444"), 0.28)
        for u in self.unrouted_nets:
            r = 1.4
            circ = self.scene.addEllipse(u.jam_x - r, u.jam_y - r, r * 2.0, r * 2.0, jam_pen)
            circ.setZValue(40)
            circ.setToolTip(f"UNROUTED {u.net_name} @ ({u.jam_x:.2f}, {u.jam_y:.2f}): {u.reason}")
            l1 = self.scene.addLine(u.jam_x - 0.9, u.jam_y - 0.9, u.jam_x + 0.9, u.jam_y + 0.9, x_pen)
            l2 = self.scene.addLine(u.jam_x - 0.9, u.jam_y + 0.9, u.jam_x + 0.9, u.jam_y - 0.9, x_pen)
            l1.setZValue(41)
            l2.setZValue(41)
            j_lbl = self.scene.addSimpleText(f"JAM: {u.net_name}", font)
            j_lbl.setBrush(QBrush(QColor("#F87171")))
            j_lbl.setPos(u.jam_x + 1.2, u.jam_y - 1.2)
            j_lbl.setZValue(42)

    def _set_running_state(self, running: bool, message: str = "") -> None:
        self.btn_route.setEnabled(not running)
        self.btn_place_preview.setEnabled(not running)
        self.btn_export.setEnabled(not running)
        if running:
            self._busy_seconds = 0
            self._busy_base_msg = message or "Polaris đang chạy..."
            self.btn_route.setText("⏳ Đang chạy...")
            self.lbl_busy.setText(f"⏳ {self._busy_base_msg} (0s)")
            self.busy_banner.setVisible(True)
            self.statusBar().showMessage(self._busy_base_msg)
            QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
            self._busy_timer.start()
        else:
            self._busy_timer.stop()
            self.btn_route.setText("Run Polaris")
            self.busy_banner.setVisible(False)
            while QApplication.overrideCursor() is not None:
                QApplication.restoreOverrideCursor()

    def _on_busy_tick(self) -> None:
        self._busy_seconds += 1
        self.lbl_busy.setText(f"⏳ {self._busy_base_msg} ({self._busy_seconds}s)")

    def _on_place_preview_clicked(self) -> None:
        if not self.board:
            QMessageBox.warning(self, "No Board", "Please open a .kicad_pcb file first.")
            return
        self._place_seed += 1
        self._set_running_state(True, "Đang sắp xếp linh kiện trong Edge.Cuts...")
        self._worker = RouterWorker(
            self.board,
            self.guide_paths,
            self.spin_grid.value(),
            auto_place=True,
            place_only=True,
            seed=self._place_seed,
            locked_refs=self.locked_refs,
        )
        self._worker.finished_routing.connect(self._on_routing_finished)
        self._worker.placement_unfit.connect(self._on_placement_unfit)
        self._worker.failed_routing.connect(self._on_routing_failed)
        self._worker.start()

    def _on_route_clicked(self) -> None:
        if not self.board:
            QMessageBox.warning(self, "No Board", "Please open a .kicad_pcb file first.")
            return
        auto_place = self.combo_mode.currentIndex() == 1
        mode_msg = (
            "Đang sắp xếp linh kiện & đi dây (Rust Core)..."
            if auto_place
            else "Đang đi dây với Rust Core (R-tree DRC + A* + Bus Bundling)..."
        )
        self._set_running_state(True, mode_msg)
        self._worker = RouterWorker(
            self.board,
            self.guide_paths,
            self.spin_grid.value(),
            auto_place=auto_place,
            place_only=False,
            seed=self._place_seed,
            layer_mode=self.combo_layer_mode.currentData() or "two_layer",
            locked_refs=self.locked_refs,
            diy_mode=self.chk_diy.isChecked(),
            min_trace_width_mm=self._min_trace_width_mm(),
            route_gnd=self.chk_route_gnd.isChecked(),
        )
        self._worker.finished_routing.connect(self._on_routing_finished)
        self._worker.placement_unfit.connect(self._on_placement_unfit)
        self._worker.failed_routing.connect(self._on_routing_failed)
        self._worker.start()

    def _on_placement_unfit(self, err_msg: str) -> None:
        self._set_running_state(False)
        self.statusBar().showMessage("Auto-Placement failed: components do not fit in Edge.Cuts.")
        QMessageBox.critical(
            self,
            "Không vừa trong Edge.Cuts",
            f"Không thể tự động sắp xếp linh kiện vừa bên trong viền mạch (Edge.Cuts):\n\n{err_msg}",
        )

    def _on_routing_finished(self, summary: RoutingSummary | None, moved: dict | None) -> None:
        self._set_running_state(False)
        if moved:
            self.footprint_moves.update(moved)
        if summary is None:
            self._render_board()
            self.statusBar().showMessage(
                f"Auto-Place Preview complete ({len(self.footprint_moves)} footprints placed inside Edge.Cuts)."
            )
            return
        self.routed_segments = summary.segments
        self.routed_vias = summary.vias
        self.unrouted_nets = summary.unrouted_nets
        self._populate_net_table()
        self._render_board()
        msg = (
            f"Routed {summary.routed_nets}/{summary.total_nets} nets | "
            f"{summary.bundled_groups} bus bundles | "
            f"{summary.length_matched_groups} matched groups | "
            f"{len(summary.segments)} segments, {len(summary.vias)} vias"
        )
        if moved:
            msg = f"Placed {len(moved)} footprints | " + msg
        if summary.failed_nets:
            msg += f" | Failed: {', '.join(summary.failed_nets[:5])}"
        if summary.skipped_gnd_nets:
            msg += (
                f" | Bỏ qua GND ({len(summary.skipped_gnd_nets)}): "
                f"{', '.join(summary.skipped_gnd_nets[:3])}"
            )
        self.statusBar().showMessage(msg)

    def _on_routing_failed(self, err: str) -> None:
        self._set_running_state(False)
        QMessageBox.critical(self, "Routing Error", f"Rust core failed:\n{err}")
        self.statusBar().showMessage("Routing failed.")

    def _on_export_clicked(self) -> None:
        if not self.board or (not self.routed_segments and not self.footprint_moves):
            QMessageBox.information(self, "Nothing to Export", "Run Polaris first to place or route.")
            return
        try:
            routed_ids = {s.net_id for s in self.routed_segments}
            out = export_routes_to_kicad_pcb(
                self.board.file_path,
                self.routed_segments,
                self.routed_vias,
                clear_existing_unrouted_nets=routed_ids,
                create_backup=True,
                footprint_moves=self.footprint_moves or None,
            )
            self.statusBar().showMessage(f"Exported {len(self.routed_segments)} segments to {out.name} (.bak created)")
            if self.from_kicad:
                import json as _json
                diff_path = Path(self.board.file_path).with_suffix(".polaris_diff.json")
                diff_payload = {
                    "footprint_moves": [
                        {"ref": ref, "x": x, "y": y, "angle": a}
                        for ref, (x, y, a) in self.footprint_moves.items()
                    ],
                    "segments": [
                        {
                            "x1": s.x1, "y1": s.y1, "x2": s.x2, "y2": s.y2,
                            "width": s.width, "layer": s.layer, "net_id": s.net_id,
                            "net_name": self.board.nets[s.net_id].name if s.net_id in self.board.nets else "",
                        }
                        for s in self.routed_segments
                    ],
                    "vias": [
                        {
                            "x": v.x, "y": v.y, "size": v.size,
                            "drill": v.drill, "net_id": v.net_id,
                            "net_name": self.board.nets[v.net_id].name if v.net_id in self.board.nets else "",
                        }
                        for v in self.routed_vias
                    ],
                }
                diff_path.write_text(_json.dumps(diff_payload), encoding="utf-8")
                QMessageBox.information(
                    self,
                    "Export Complete",
                    "Placement & routes saved! Returning to KiCad to apply changes live.",
                )
                self.close()
        except Exception as exc:
            QMessageBox.critical(self, "Export Error", f"Failed to write .kicad_pcb:\n{exc}")


def main(argv: list[str] | None = None) -> int:
    args = argv if argv is not None else sys.argv[1:]
    initial_pcb = None
    from_kicad = False
    for a in args:
        if a == "--from-kicad":
            from_kicad = True
        elif not a.startswith("-"):
            initial_pcb = a

    app = QApplication(sys.argv)
    win = PolarisMainWindow(initial_pcb=initial_pcb, from_kicad=from_kicad)
    win.show()
    return app.exec()
