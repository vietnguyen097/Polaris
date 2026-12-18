# Polaris — Structured & Topology-Aware PCB Autorouter for KiCad

![Python](https://img.shields.io/badge/Python-3.12%2B-3776AB?logo=python&logoColor=white)
![Rust](https://img.shields.io/badge/Rust-2021-000000?logo=rust&logoColor=white)
![PySide6](https://img.shields.io/badge/UI-PySide6-41CD52?logo=qt&logoColor=white)
![KiCad](https://img.shields.io/badge/KiCad-ActionPlugin-314CB0?logo=kicad&logoColor=white)
![Platform](https://img.shields.io/badge/Platform-Windows-0078D6?logo=windows&logoColor=white)

**Polaris** là bộ công cụ tự động đi dây (autorouter) và sắp xếp linh kiện (auto-placer) có nhận thức cấu trúc mạch dành cho **KiCad**. Dự án kết hợp **tầng suy luận thông minh & giao diện 2D bằng Python (`polaris_py`)**, **lõi thuật toán hiệu năng cao viết bằng Rust (`core_rust`)**, và **KiCad ActionPlugin (`kicad_plugin`)** để áp dụng kết quả trực tiếp vào bản vẽ `.kicad_pcb`.

---

## Tải xuống nhanh (Windows — v1.0)

| Phiên bản | Mô tả | Dung lượng | Tải về |
| :--- | :--- | :---: | :--- |
| **Polaris Setup v1.0** *(Khuyên dùng)* | Trình cài đặt tự động: cài `Polaris.exe` và tự động tích hợp KiCad ActionPlugin | ~52.8 MB | [![Download Polaris-Setup-v1.0.exe](https://img.shields.io/badge/Download-Polaris--Setup--v1.0.exe-2E7D32?style=for-the-badge&logo=windows&logoColor=white)](dist/Polaris-Setup-v1.0.exe?raw=true) |
| **Polaris v1.0 (Standalone)** | Bản chạy trực tiếp (portable), không cần cài đặt | ~45.1 MB | [![Download Polaris-v1.0.exe](https://img.shields.io/badge/Download-Polaris--v1.0.exe-1976D2?style=for-the-badge&logo=windows&logoColor=white)](dist/Polaris-v1.0.exe?raw=true) |

---

## Tính năng chính

### 1. Suy luận Net 4 tầng (4-Tier Net Classification & Inference Engine)
Tự động phân loại net và đề xuất độ rộng đường mạch, chính sách via trước khi đi dây (`polaris_py/inference.py`):
- **Tier 1 (Naming & Pin Heuristic):** Nhận diện theo tên net và tên chân kết nối: Power (`VCC`, `VDD`, `3V3`, `5V`, `12V`, `24V`, `VMOT`...), Ground (`GND`, `VSS`, `0V`, `RTN`, `COM`...), Motor/Actuator, Differential Pairs (`_P`/`_N`, `+`/`-`, `_DP`/`_DN`), Data Bus, `SPI`, `I2C`, `UART` và Clock/High-Speed.
- **Tier 2 (KiCad Net Class):** Kế thừa các quy tắc Net Class đã thiết lập sẵn trong file `.kicad_pcb`.
- **Tier 3A (Part-Aware IC Driver Database):** Tự động nhận diện các IC điều khiển động cơ/công suất phổ biến từ `data/ic_driver_db.json` (như `A4988`, `DRV8825`, `TMC2208`/`2209`/`5160`, `TB6600`/`DM542`, `L298N`, `L293D`/`DRV8833`/`TB6612FNG`, `BTS7960`/`IBT-2`, `DRV8301`/`DRV8313`/`SimpleFOC`, `ULN2003`/`2803`, Power MOSFETs) để phân biệt chân công suất và chân logic.
- **Tier 3B (Physical Bus Detection):** Tự phát hiện nhóm bus vật lý khi có từ 3 pad liền kề trở lên nối giữa cùng 2 linh kiện.
- **Tier 4 (Manual Override):** Cho phép chỉnh sửa trực tiếp trên bảng Net Inspector: Category, Motor/Load Preset, dòng tải, $\Delta T$, độ rộng đường mạch, chính sách Via (`Auto`, `Ít via`, `Cân bằng`, `Nhiều via`) và nhóm Length Matching.

### 2. Tính toán độ rộng mạch chuẩn IPC-2152 / IPC-2221
- Tự động tính độ rộng đường mạch an toàn dựa trên dòng tải ($I$), độ tăng nhiệt cho phép ($\Delta T$) và độ dày lớp đồng (`0.5 oz`, `1.0 oz`, `2.0 oz`) (`polaris_py/ipc2152.py`).
- Tích hợp sẵn **24 preset tải/động cơ** trong `data/motor_presets.json` (Stepper `28BYJ-48`, `NEMA 14/17/23/34`, RC Servo, Brushed DC, BLDC, Relay, Solenoid, LED Strip, Heated Bed, Power Rails).
- Tự động **neck-down** khi độ rộng đường mạch tính toán lớn hơn kích thước pad của IC.

### 3. Lõi định tuyến & sắp xếp Rust hiệu năng cao (`core_rust`)
- **`drc_rtree.rs`:** Chỉ mục không gian R-Tree (`rstar` + `geo`) kiểm tra DRC theo thời gian thực và bảo vệ biên bo `Edge.Cuts`.
- **`grid_astar.rs`:** Thuật toán **Multi-Source Steiner A\*** trên lưới thích ứng (coarse/fine), hỗ trợ Congestion History, **Rip-up & Reroute** (tối đa 25 vòng lặp) và lực đẩy tránh pad (pad repulsion).
- **`bus_bundler.rs`:** River Routing / gom bó song song cho các nhóm Bus.
- **`path_smoother.rs`:** Làm mượt đường đi theo chuẩn octilinear (45°/90°), loại bỏ góc nhọn.
- **`length_matcher.rs`:** Cân bằng độ dài (serpentine meanders) an toàn DRC cho differential pairs và các nhóm bus đồng bộ.
- **`auto_placer.rs` + `polaris_py/clustering.py`:** Gom cụm linh kiện phụ trợ (tụ lọc nguồn, thạch anh) quanh IC chủ, tự giữ cố định các linh kiện cơ khí (lỗ bắt vít, USB, jack nguồn, công tắc, màn hình) và sắp xếp tối ưu bên trong `Edge.Cuts`.

### 4. Giao diện 2D trực quan & Tùy chọn chế độ mạch (`polaris_py/ui_main.py`)
- Hỗ trợ đi dây **2 lớp (`F.Cu + B.Cu`)** và **1 lớp (`Chỉ F.Cu` hoặc `Chỉ B.Cu`)**.
- Chế độ **Mạch DIY** (độ rộng tối thiểu `0.50 mm`) và **Mạch nhà máy / chuẩn** (độ rộng tối thiểu `0.20 mm`), tùy chỉnh độ rộng tối thiểu và bước lưới (`0.10–1.00 mm`).
- Tùy chọn bật/tắt **Đi dây GND** (đi dây ở độ ưu tiên thấp nhất hoặc bỏ qua khi mạch dùng phủ đồng Copper Pour).
- Công cụ **Draw Guide Path** cho phép vẽ đường dẫn hướng trực tiếp trên bản vẽ 2D; chuột phải lên footprint để khóa/mở khóa vị trí khi Auto-Place.

### 5. Tích hợp KiCad ActionPlugin (`kicad_plugin/`)
- Khởi chạy trực tiếp từ KiCad PCB Editor qua **`Tools → External Plugins → Polaris Autorouter`** (hoặc biểu tượng trên thanh công cụ).
- Tự động flush board hiện tại, chạy Polaris và áp dụng ngay track, via, vị trí footprint mới vào board đang mở qua file diff (`.polaris_diff.json`).

---

## Cấu trúc dự án

```text
Polaris/
├── core_rust/                  # Lõi thuật toán Rust (polaris_core.exe)
│   ├── Cargo.toml
│   └── src/
│       ├── main.rs             # Điều phối CLI (--mode place / route) & Rip-up/Reroute
│       ├── types.rs            # Schema JSON giao tiếp Python <-> Rust
│       ├── drc_rtree.rs        # R-Tree DRC & OutlineGuard (Edge.Cuts)
│       ├── grid_astar.rs       # Multi-Source Steiner A* & Congestion History
│       ├── bus_bundler.rs      # River Routing cho Bus
│       ├── path_smoother.rs    # Làm mượt octilinear 45°/90°
│       ├── length_matcher.rs   # Cân bằng độ dài (meander)
│       └── auto_placer.rs      # Sắp xếp linh kiện theo cụm & luồng tín hiệu
├── polaris_py/                 # Tầng suy luận Python & Giao diện PySide6
│   ├── app.py                  # Entry point của Polaris.exe
│   ├── ui_main.py              # Giao diện 2D Viewer, Guide Path & Net Inspector
│   ├── inference.py            # Bộ suy luận Net 4 tầng
│   ├── ipc2152.py              # Công thức IPC-2152 / IPC-2221
│   ├── clustering.py           # Gom cụm linh kiện & phân vùng Power/Logic
│   ├── parser.py               # Đọc/xuất file .kicad_pcb (kiutils)
│   ├── router_bridge.py        # Cầu nối JSON/subprocess tới polaris_core.exe
│   ├── models.py               # Dataclasses & Enums
│   └── paths.py                # Định vị tài nguyên cho dev mode & PyInstaller
├── data/
│   ├── ic_driver_db.json       # Cơ sở dữ liệu IC driver động cơ / MOSFET
│   └── motor_presets.json      # 24 preset tải/động cơ kèm dòng & độ rộng đề xuất
├── dist/                       # File thực thi Windows phát hành sẵn
│   ├── Polaris-Setup-v1.0.exe  # Trình cài đặt Windows + KiCad ActionPlugin
│   └── Polaris-v1.0.exe        # Bản chạy độc lập (Standalone)
├── kicad_plugin/               # KiCad ActionPlugin
│   ├── __init__.py
│   ├── polaris_plugin.py
│   └── polaris_icon.png
├── installer/
│   └── setup_installer.py      # Bộ cài đặt Windows (Polaris-Setup.exe)
├── tests/                      # Bộ kiểm thử tự động (pytest)
│   ├── pcb_fixtures.py
│   └── test_polaris.py
├── build_release.ps1           # Script PowerShell build Polaris.exe & Polaris-Setup.exe
├── build_exe.bat               # Batch wrapper chạy build_release.ps1
└── *.kicad_pcb                 # Các file PCB mẫu để thử nghiệm
```

---

## Cài đặt

### Cách 1: Dành cho người dùng cuối (Windows)
1. Bấm tải **[Polaris-Setup-v1.0.exe](dist/Polaris-Setup-v1.0.exe?raw=true)** và chạy file vừa tải:
   - Trình cài đặt tự động chép `Polaris.exe` vào `%LOCALAPPDATA%\Polaris\`.
   - Tự động cài KiCad ActionPlugin vào `Documents\KiCad\<version>\scripting\plugins\polaris\`.
2. Hoặc tải **[Polaris-v1.0.exe](dist/Polaris-v1.0.exe?raw=true)** để chạy trực tiếp ở chế độ độc lập (standalone) không cần cài đặt.

### Cách 2: Chạy từ mã nguồn (Development)
**Yêu cầu:**
- **Python 3.12+**
- **Rust toolchain** (`rustc` & `cargo`)

**Các bước thực hiện (PowerShell trên Windows):**

```powershell
# 1. Tạo và kích hoạt môi trường ảo Python
python -m venv .venv
.\.venv\Scripts\Activate.ps1

# 2. Cài đặt các thư viện Python cần thiết
pip install PySide6 kiutils pytest pyinstaller

# 3. Biên dịch lõi Rust (Release)
cargo build --release --manifest-path core_rust\Cargo.toml

# 4. Chạy ứng dụng Polaris
.\.venv\Scripts\python.exe -m polaris_py.app
```

---

## Hướng dẫn sử dụng nhanh

1. **Mở mạch:**
   - *Standalone:* Mở `Polaris.exe` → bấm **Open .kicad_pcb** để chọn file mạch.
   - *Từ KiCad:* Mở mạch trong KiCad PCB Editor → chọn **`Tools → External Plugins → Polaris Autorouter`**.
2. **Kiểm tra suy luận Net:** Xem danh sách net, phân loại tự động và độ rộng mạch đề xuất ở bảng bên phải. Nếu cần điều chỉnh riêng cho net nào, chọn net đó ở khung **Tier 4: Net Override & IPC-2152 Calculator** và bấm **Apply Override**.
3. **Chọn cấu hình đi dây:**
   - Chọn chế độ: **1. Chỉ đi dây (Route Only)** hoặc **2. Sắp xếp trong Edge.Cuts & Đi dây**.
   - Chọn số lớp (**2 Lớp F.Cu + B.Cu**, **Chỉ F.Cu**, hoặc **Chỉ B.Cu**), bật/tắt **Mạch DIY**, **Đi dây GND**, chỉnh độ rộng tối thiểu, bước lưới và độ dày đồng.
   - *(Tùy chọn)* Bấm **Draw Guide Path** để vẽ hành lang ưu tiên cho net đang chọn, hoặc chuột phải lên linh kiện để khóa/mở khóa vị trí.
4. **Chạy Polaris:** Bấm **Run Polaris** (hoặc **Auto-Place / Re-roll** để xem trước phương án sắp xếp linh kiện).
5. **Xuất kết quả:** Bấm **Export .kicad_pcb** (hoặc **Save & Export to KiCad** khi mở từ plugin để cập nhật trực tiếp vào KiCad).

---

## Build bản phát hành `.exe` & Kiểm thử

### Build `Polaris.exe` và `Polaris-Setup.exe`
Chạy từ thư mục gốc bằng PowerShell hoặc nhấp đúp `build_exe.bat`:

```powershell
.\build_release.ps1
```

Các file đầu ra sẽ nằm trong thư mục `dist\`:
- `dist\Polaris.exe` (và `dist\Polaris-v1.0.exe`)
- `dist\Polaris-Setup.exe` (và `dist\Polaris-Setup-v1.0.exe`)

### Chạy kiểm thử tự động (Tests)

```powershell
.\.venv\Scripts\pytest.exe
```

---

## Công nghệ sử dụng

| Thành phần | Công nghệ / Thư viện |
| :--- | :--- |
| **Ngôn ngữ & Runtime** | Python 3.12, Rust 2021 |
| **Giao diện Desktop** | PySide6 (Qt6 GraphicsView) |
| **Đọc/Ghi KiCad PCB** | `kiutils`, KiCad `pcbnew` ActionPlugin API |
| **Hình học & Không gian Rust** | `rstar` (R-Tree), `geo`, `pathfinding`, `serde`, `serde_json` |
| **Đóng gói Windows** | PyInstaller (`Polaris.spec`, `Polaris-Setup.spec`) |
