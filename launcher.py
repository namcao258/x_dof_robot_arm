# -*- coding: utf-8 -*-
"""
xDOF Robot Arm - Launcher

Script launcher giup nguoi dung de dang chon che do chay
"""

import sys
import os


def print_banner():
    """Print welcome banner"""
    print("=" * 70)
    print("  xDOF ROBOT ARM - Kinematics Toolkit")
    print("  Real-time Control & Visualization")
    print("=" * 70)
    print()


def print_menu():
    """Print main menu"""
    print("Chon che do chay:")
    print()
    print("  1. Tkinter GUI (Desktop) - KHUYEN NGHI!")
    print("  2. Web GUI (Browser)")
    print("  3. Chay vi du (Examples)")
    print("  4. Chay demo tu dong")
    print("  5. Che do tuong tac (Interactive CLI)")
    print("  6. Test Forward Kinematics")
    print("  7. Test Inverse Kinematics")
    print("  8. Motor Selection GUI (Simple)")
    print("  9. Motor Selection GUI (Advanced - with DH)")
    print(" 10. DH from Image Tool - Extract DH from robot image! - NEW!")
    print()
    print("  0. Thoat")
    print()
    print("=" * 70)


def run_tkinter_gui():
    """Run Tkinter GUI"""
    print("\nDang khoi dong Tkinter GUI...")
    print("Dong cua so GUI de thoat.\n")
    try:
        import gui_realtime
        gui_realtime.main()
    except Exception as e:
        print(f"Loi: {e}")
        print("\nKiem tra da cai dat matplotlib chua:")
        print("  pip install matplotlib")


def run_web_gui():
    """Run Web GUI"""
    print("\nDang khoi dong Web GUI...")
    print("Nhan Ctrl+C de dung server.\n")
    try:
        import web_gui
        web_gui.main()
    except ImportError:
        print("Loi: Chua cai Flask!")
        print("\nCai dat Flask va Plotly:")
        print("  pip install flask plotly")
        print("\nSau do chay lai launcher.")
    except Exception as e:
        print(f"Loi: {e}")


def run_examples():
    """Run examples"""
    print("\nDang chay examples...")
    try:
        import example
        example.main_menu()
    except Exception as e:
        print(f"Loi: {e}")


def run_demo():
    """Run demo"""
    print("\nDang chay demo...")
    try:
        from main import RobotArmApp
        app = RobotArmApp('2dof')
        app.run_demo()
    except Exception as e:
        print(f"Loi: {e}")


def run_interactive():
    """Run interactive mode"""
    print("\nChe do tuong tac...")
    try:
        from main import RobotArmApp
        app = RobotArmApp('2dof')
        app.interactive_mode()
    except Exception as e:
        print(f"Loi: {e}")


def test_fk():
    """Test Forward Kinematics"""
    print("\n" + "=" * 70)
    print("TEST FORWARD KINEMATICS")
    print("=" * 70)

    try:
        from d_h_table import create_2dof_planar
        from fk import ForwardKinematics
        import numpy as np

        print("\nTao robot 2-DOF...")
        robot = create_2dof_planar()
        fk = ForwardKinematics(robot)

        print("Tinh FK cho goc khop [45, 30] degrees...")
        joints = np.array([45, 30])
        position = fk.get_position(joints)

        print(f"\nKet qua:")
        print(f"  Goc khop: {joints}")
        print(f"  Vi tri end-effector: {position}")

        # Visualize
        print("\nHien thi visualization...")
        from visualization import RobotVisualizer
        import matplotlib.pyplot as plt

        viz = RobotVisualizer(robot)
        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection='3d')
        viz.plot_robot(joints, ax=ax, show_frames=True)
        plt.show()

        print("\n" + "=" * 70)
        print("TEST THANH CONG!")
        print("=" * 70)

    except Exception as e:
        print(f"\nLoi: {e}")
        import traceback
        traceback.print_exc()


def test_ik():
    """Test Inverse Kinematics"""
    print("\n" + "=" * 70)
    print("TEST INVERSE KINEMATICS")
    print("=" * 70)

    try:
        from d_h_table import create_2dof_planar
        from fk import ForwardKinematics
        from invk import InverseKinematics
        import numpy as np

        print("\nTao robot 2-DOF...")
        robot = create_2dof_planar()
        fk = ForwardKinematics(robot)
        ik = InverseKinematics(robot, fk)

        print("Giai IK cho vi tri muc tieu [1.2, 0.8, 0]...")
        target = np.array([1.2, 0.8, 0])
        solution = ik.solve(target)

        print(f"\nKet qua:")
        print(f"  Vi tri muc tieu: {target}")
        print(f"  Thanh cong: {solution.success}")
        print(f"  Goc khop: {solution.joint_values}")
        print(f"  Sai so: {solution.error:.6f}")
        print(f"  So vong lap: {solution.iterations}")

        # Verify
        print("\nKiem tra voi FK...")
        computed = fk.get_position(solution.joint_values)
        print(f"  Vi tri tinh lai: {computed}")
        print(f"  Chenh lech: {np.linalg.norm(target - computed):.6f}")

        print("\n" + "=" * 70)
        print("TEST THANH CONG!")
        print("=" * 70)

    except Exception as e:
        print(f"\nLoi: {e}")
        import traceback
        traceback.print_exc()


def run_motor_selection_gui():
    """Run Motor Selection GUI (Simple)"""
    print("\nDang khoi dong Motor Selection GUI (Simple)...")
    print("Dong cua so GUI de thoat.\n")
    try:
        import motor_selection_gui
        motor_selection_gui.main()
    except Exception as e:
        print(f"Loi: {e}")
        print("\nKiem tra da co file motor_selection_gui.py chua")


def run_motor_selection_gui_advanced():
    """Run Motor Selection GUI (Advanced with DH)"""
    print("\nDang khoi dong Motor Selection GUI (Advanced)...")
    print("GUI nay tich hop DH parameters de tinh toan cho toan bo robot.")
    print("Dong cua so GUI de thoat.\n")
    try:
        import motor_selection_gui_advanced
        motor_selection_gui_advanced.main()
    except Exception as e:
        print(f"Loi: {e}")
        print("\nKiem tra da co file motor_selection_gui_advanced.py chua")


def run_dh_from_image():
    """Run DH from Image Tool"""
    print("\nDang khoi dong DH from Image Tool...")
    print("Tool nay giup trich xuat DH parameters tu hinh anh robot.")
    print("Dong cua so GUI de thoat.\n")
    try:
        import dh_from_image
        dh_from_image.main()
    except Exception as e:
        print(f"Loi: {e}")
        print("\nKiem tra da co file dh_from_image.py chua")
        import traceback
        traceback.print_exc()


def check_dependencies():
    """Check if required packages are installed"""
    print("\nKiem tra cac thu vien...")

    required = {
        'numpy': 'numpy',
        'matplotlib': 'matplotlib',
    }

    optional = {
        'scipy': 'scipy',
        'flask': 'flask',
        'plotly': 'plotly',
    }

    missing_required = []
    missing_optional = []

    for name, package in required.items():
        try:
            __import__(package)
            print(f"  [OK] {name}")
        except ImportError:
            print(f"  [MISSING] {name}")
            missing_required.append(package)

    for name, package in optional.items():
        try:
            __import__(package)
            print(f"  [OK] {name} (optional)")
        except ImportError:
            print(f"  [MISSING] {name} (optional)")
            missing_optional.append(package)

    print()

    if missing_required:
        print("CANH BAO: Cac thu vien bat buoc chua duoc cai dat:")
        print(f"  pip install {' '.join(missing_required)}")
        print()
        return False

    if missing_optional:
        print("Luu y: Mot so tinh nang can cai them:")
        print(f"  pip install {' '.join(missing_optional)}")
        print()

    return True


def main():
    """Main launcher"""
    print_banner()

    # Check dependencies
    if not check_dependencies():
        print("Vui long cai dat cac thu vien bat buoc truoc!")
        return

    while True:
        print_menu()

        try:
            choice = input("Nhap lua chon cua ban (0-10): ").strip()

            if choice == '0':
                print("\nTam biet!")
                break

            elif choice == '1':
                run_tkinter_gui()

            elif choice == '2':
                run_web_gui()

            elif choice == '3':
                run_examples()

            elif choice == '4':
                run_demo()

            elif choice == '5':
                run_interactive()

            elif choice == '6':
                test_fk()

            elif choice == '7':
                test_ik()

            elif choice == '8':
                run_motor_selection_gui()

            elif choice == '9':
                run_motor_selection_gui_advanced()

            elif choice == '10':
                run_dh_from_image()

            else:
                print("\nLua chon khong hop le! Vui long nhap 0-10.")

            print("\n")
            input("Nhan Enter de tiep tuc...")
            print("\n")

        except KeyboardInterrupt:
            print("\n\nTam biet!")
            break
        except Exception as e:
            print(f"\nLoi: {e}")
            import traceback
            traceback.print_exc()


if __name__ == "__main__":
    main()
