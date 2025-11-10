# Hướng dẫn Build Standalone Application

## Giới thiệu

Tài liệu này hướng dẫn cách build xDOF Robotics Toolkit thành file .exe standalone có thể chạy trên máy Windows mà không cần cài đặt Python.

## Yêu cầu

### 1. Python và Dependencies

Đảm bảo đã cài đặt Python 3.7+ và các thư viện cần thiết:

```bash
pip install numpy matplotlib scipy pyinstaller pillow
```

### 2. PyInstaller

PyInstaller sẽ được cài đặt tự động khi chạy build script. Hoặc cài thủ công:

```bash
pip install pyinstaller
```

## Cách Build

### Phương pháp 1: Sử dụng Build Script (Khuyên dùng)

Đơn giản nhất, chỉ cần chạy:

```bash
build.bat
```

Script sẽ tự động:
1. Kiểm tra và cài đặt PyInstaller nếu cần
2. Xóa build cũ
3. Build ứng dụng mới
4. Thông báo kết quả

### Phương pháp 2: Chạy PyInstaller thủ công

```bash
# Clean build cũ
rmdir /s /q build dist

# Build với spec file
pyinstaller --clean robotics_app.spec
```

### Phương pháp 3: Build nhanh (không dùng spec file)

```bash
pyinstaller --onefile --windowed --name "xDOF_Robotics_Toolkit" robotics_app.py
```

**Lưu ý**: Phương pháp này có thể thiếu một số dependencies.

## Kết quả Build

Sau khi build thành công:

```
dist/
└── xDOF_Robotics_Toolkit.exe    # File executable
```

File .exe này có thể:
- Chạy độc lập trên Windows
- Không cần cài Python
- Không cần cài thư viện numpy, matplotlib, scipy
- Kích thước khoảng 200-300 MB (bao gồm tất cả dependencies)

## Cấu trúc Files

### robotics_app.py
Entry point chính của ứng dụng. File này sẽ được PyInstaller build thành .exe.

```python
# Khởi động GUI Advanced
import motor_selection_gui_advanced
motor_selection_gui_advanced.main()
```

### robotics_app.spec
File cấu hình PyInstaller:
- Định nghĩa files cần include
- Hidden imports
- Data files (documentation)
- Build options

### build.bat
Script tự động hóa quá trình build trên Windows.

## Tùy chỉnh Build

### 1. Thay đổi tên executable

Trong `robotics_app.spec`, sửa:

```python
exe = EXE(
    ...
    name='xDOF_Robotics_Toolkit',  # Đổi tên ở đây
    ...
)
```

### 2. Ẩn console window

Trong `robotics_app.spec`:

```python
exe = EXE(
    ...
    console=False,  # False = ẩn console, True = hiện console
    ...
)
```

**Khuyên dùng `console=True`** để debug nếu có lỗi.

### 3. Thêm icon

1. Chuẩn bị file `icon.ico`
2. Trong `robotics_app.spec`:

```python
exe = EXE(
    ...
    icon='icon.ico',  # Đường dẫn đến file icon
    ...
)
```

### 4. Giảm kích thước file

Trong `robotics_app.spec`:

```python
exe = EXE(
    ...
    upx=True,  # Nén file bằng UPX
    ...
)
```

**Lưu ý**: Cần cài đặt UPX: https://upx.github.io/

### 5. Build thành folder (thay vì single file)

Thay đổi spec file:

```python
# Thay vì EXE với onefile, tách ra:
exe = EXE(
    pyz,
    a.scripts,
    [],  # Để trống
    exclude_binaries=True,
    ...
)

coll = COLLECT(
    exe,
    a.binaries,
    a.zipfiles,
    a.datas,
    strip=False,
    upx=True,
    name='xDOF_Robotics_Toolkit'
)
```

Kết quả: folder `dist/xDOF_Robotics_Toolkit/` với nhiều files.

**Ưu điểm**: Khởi động nhanh hơn
**Nhược điểm**: Nhiều files, khó phân phối

## Troubleshooting

### Lỗi: Module not found

**Nguyên nhân**: PyInstaller không phát hiện được module.

**Giải pháp**: Thêm vào `hiddenimports` trong spec file:

```python
hiddenimports = [
    'numpy',
    'matplotlib',
    'module_bi_thieu',  # Thêm ở đây
]
```

### Lỗi: Failed to execute script

**Nguyên nhân**: Thiếu data files hoặc DLL.

**Giải pháp**:
1. Build với `console=True` để xem lỗi chi tiết
2. Thêm missing files vào `datas`:

```python
datas = [
    ('missing_file.txt', '.'),
]
```

### Lỗi: Import error khi chạy .exe

**Nguyên nhân**: Antivirus hoặc Windows Defender chặn.

**Giải pháp**:
1. Thêm exception cho file .exe
2. Code signing (cho production)

### File .exe quá lớn

**Giải pháp**:
1. Dùng UPX compression
2. Exclude unused modules trong spec:

```python
excludes=[
    'test',
    'tests',
    'pytest',
    'tkinter.test',
]
```

3. Dùng virtual environment sạch khi build

### Build chậm

**Tip**:
- Dùng `--clean` chỉ khi cần
- Không dùng `--clean` cho build lặp lại:
  ```bash
  pyinstaller robotics_app.spec  # Không có --clean
  ```

## Phân phối Application

### Cách 1: Chỉ file .exe

```
xDOF_Robotics_Toolkit.exe    # ~200-300 MB
```

Gửi file này cho người dùng. Họ chỉ cần double-click để chạy.

### Cách 2: Đóng gói với Installer

Dùng tools như:
- **Inno Setup** (miễn phí): http://www.jrsoftware.org/isinfo.php
- **NSIS**: https://nsis.sourceforge.io/
- **WiX Toolset**: https://wixtoolset.org/

### Cách 3: Portable Package

Tạo folder chứa:
```
xDOF_Robotics_Toolkit/
├── xDOF_Robotics_Toolkit.exe
├── README.md
├── MOTOR_PLACEMENT_EXPLANATION.md
└── FINAL_SUMMARY.md
```

Nén thành ZIP để phân phối.

## Best Practices

### 1. Test trên máy sạch

Sau khi build, test .exe trên máy Windows sạch (không có Python):
- Virtual machine
- Máy người dùng khác

### 2. Version control

Thêm vào `.gitignore`:
```
build/
dist/
*.spec~
__pycache__/
*.pyc
```

### 3. Automated build

Tạo CI/CD pipeline với GitHub Actions:

```yaml
name: Build Windows App
on: [push]
jobs:
  build:
    runs-on: windows-latest
    steps:
      - uses: actions/checkout@v2
      - uses: actions/setup-python@v2
      - run: pip install -r requirements.txt
      - run: pyinstaller robotics_app.spec
      - uses: actions/upload-artifact@v2
        with:
          name: windows-app
          path: dist/xDOF_Robotics_Toolkit.exe
```

## Thông tin thêm

### PyInstaller Documentation

- Official docs: https://pyinstaller.org/en/stable/
- Spec files: https://pyinstaller.org/en/stable/spec-files.html
- Advanced usage: https://pyinstaller.org/en/stable/advanced-topics.html

### Alternative Tools

Ngoài PyInstaller, có thể dùng:
- **cx_Freeze**: https://cx-freeze.readthedocs.io/
- **py2exe**: http://www.py2exe.org/ (chỉ Windows)
- **Nuitka**: https://nuitka.net/ (compile sang C++)

## Support

Nếu gặp vấn đề khi build:

1. Check build log trong console
2. Test với `console=True`
3. Verify all dependencies installed
4. Check PyInstaller compatibility với Python version

## Changelog

### Version 1.0 (2025)
- Initial build setup
- Support Windows x64
- Single file executable
- Include all core modules and GUI
