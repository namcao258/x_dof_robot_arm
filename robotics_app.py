# -*- coding: utf-8 -*-
"""
xDOF Robotics Toolkit - Standalone Application
Entry point for PyInstaller build
"""

import sys
import os
import io

# Fix console encoding for Vietnamese characters
if sys.platform == 'win32':
    try:
        sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')
        sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8', errors='replace')
    except:
        pass

# Add current directory to path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

def main():
    """Main application entry point"""
    print("=" * 70)
    print("  xDOF ROBOTICS TOOLKIT - Standalone Application")
    print("  Version 2.0.0")
    print("=" * 70)
    print()

    # Import and run the advanced GUI
    try:
        import motor_selection_gui_advanced
        print("Đang khởi động GUI...")
        print("Đây là phiên bản standalone, không cần cài đặt Python!")
        print()
        motor_selection_gui_advanced.main()
    except ImportError as e:
        print(f"Lỗi import: {e}")
        print("\nKhông thể khởi động GUI.")
        print("Vui lòng kiểm tra các file cần thiết.")
        input("\nNhấn Enter để thoát...")
        sys.exit(1)
    except Exception as e:
        print(f"Lỗi: {e}")
        import traceback
        traceback.print_exc()
        input("\nNhấn Enter để thoát...")
        sys.exit(1)

if __name__ == "__main__":
    main()
