# -*- coding: utf-8 -*-
"""
Motor Selection Module

Module tinh toan va lua chon dong co cho robot arm dua tren:
- Tai trong (payload)
- Moment quang tinh
- Van toc, gia toc yeu cau
- Cac thong so ky thuat cua dong co
"""

import numpy as np
from typing import Dict, List, Optional, Tuple
from dataclasses import dataclass
import json


@dataclass
class MotorSpec:
    """Motor specifications"""
    name: str
    manufacturer: str
    model: str
    rated_torque: float  # Nm
    peak_torque: float   # Nm
    rated_speed: float   # RPM
    max_speed: float     # RPM
    rated_power: float   # W
    voltage: float       # V
    current_rated: float # A
    current_peak: float  # A
    weight: float        # kg
    inertia: float       # kg.m^2
    gear_ratio: Optional[float] = None
    price: Optional[float] = None  # USD

    def __str__(self):
        return f"{self.manufacturer} {self.model} - {self.rated_torque}Nm @ {self.rated_speed}RPM"


@dataclass
class LoadRequirement:
    """Load and performance requirements"""
    payload: float              # kg - Tai trong
    link_mass: float           # kg - Khoi luong cua canh tay
    link_length: float         # m - Chieu dai canh tay
    max_velocity: float        # rad/s - Van toc goc toi da
    max_acceleration: float    # rad/s^2 - Gia toc goc toi da
    safety_factor: float = 2.0 # He so an toan
    duty_cycle: float = 0.7    # Chu ky lam viec (0-1)

    def __str__(self):
        return f"Payload: {self.payload}kg, Link: {self.link_mass}kg x {self.link_length}m"


class MotorCalculator:
    """
    Calculator for motor torque and power requirements
    """

    def __init__(self):
        self.g = 9.81  # m/s^2

    def calculate_static_torque(self, payload: float, link_mass: float,
                               link_length: float, angle: float = 90.0) -> float:
        """
        Tinh moment tinh (static torque) can thiet

        Args:
            payload: Tai trong (kg)
            link_mass: Khoi luong canh tay (kg)
            link_length: Chieu dai canh tay (m)
            angle: Goc cua canh tay so voi phuong ngang (degrees)

        Returns:
            Static torque (Nm)
        """
        angle_rad = np.deg2rad(angle)

        # Torque tu payload (tai trong o dau canh tay)
        torque_payload = payload * self.g * link_length * np.sin(angle_rad)

        # Torque tu khoi luong canh tay (tai trong o giua canh tay)
        torque_link = link_mass * self.g * (link_length / 2) * np.sin(angle_rad)

        total_torque = torque_payload + torque_link

        return total_torque

    def calculate_dynamic_torque(self, payload: float, link_mass: float,
                                 link_length: float, acceleration: float) -> float:
        """
        Tinh moment dong (dynamic torque) can thiet

        Args:
            payload: Tai trong (kg)
            link_mass: Khoi luong canh tay (kg)
            link_length: Chieu dai canh tay (m)
            acceleration: Gia toc goc (rad/s^2)

        Returns:
            Dynamic torque (Nm)
        """
        # Moment quan tinh cua tai trong
        inertia_payload = payload * (link_length ** 2)

        # Moment quan tinh cua canh tay (coi nhu막대 막대)
        inertia_link = (1/3) * link_mass * (link_length ** 2)

        total_inertia = inertia_payload + inertia_link

        # Torque = I * alpha
        torque = total_inertia * acceleration

        return torque

    def calculate_required_torque(self, req: LoadRequirement) -> Dict[str, float]:
        """
        Tinh toan tong hop moment yeu cau

        Args:
            req: Load requirements

        Returns:
            Dictionary chua cac gia tri moment
        """
        # Moment tinh o goc 90 do (toi da)
        static_torque = self.calculate_static_torque(
            req.payload, req.link_mass, req.link_length, angle=90.0
        )

        # Moment dong
        dynamic_torque = self.calculate_dynamic_torque(
            req.payload, req.link_mass, req.link_length, req.max_acceleration
        )

        # Moment ma sat va khac (estimate ~10% cua static)
        friction_torque = static_torque * 0.1

        # Tong moment can thiet (khong he so an toan)
        total_torque_raw = static_torque + dynamic_torque + friction_torque

        # Ap dung he so an toan
        total_torque_safe = total_torque_raw * req.safety_factor

        # Moment continuous (xem xet duty cycle)
        continuous_torque = total_torque_safe * req.duty_cycle

        return {
            'static_torque': static_torque,
            'dynamic_torque': dynamic_torque,
            'friction_torque': friction_torque,
            'total_raw': total_torque_raw,
            'total_with_safety': total_torque_safe,
            'continuous_required': continuous_torque,
            'peak_required': total_torque_safe
        }

    def calculate_required_power(self, torque: float, velocity: float) -> float:
        """
        Tinh cong suat yeu cau

        Args:
            torque: Moment (Nm)
            velocity: Van toc goc (rad/s)

        Returns:
            Power (W)
        """
        return torque * velocity

    def calculate_required_speed(self, velocity: float, gear_ratio: float = 1.0) -> float:
        """
        Tinh toc do dong co yeu cau (RPM)

        Args:
            velocity: Van toc goc khop (rad/s)
            gear_ratio: Ti so truyen (motor/joint)

        Returns:
            Motor speed (RPM)
        """
        # Convert rad/s to RPM
        speed_rpm = velocity * (60 / (2 * np.pi))

        # Ap dung ti so truyen
        motor_speed_rpm = speed_rpm * gear_ratio

        return motor_speed_rpm


class MotorSelector:
    """
    Motor selection engine
    """

    def __init__(self):
        self.calculator = MotorCalculator()
        self.motor_database = []
        self._load_default_motors()

    def _load_default_motors(self):
        """Load danh sach dong co mac dinh"""

        # ========== DYNAMIXEL SERVO MOTORS ==========

        # X-Series (Protocol 2.0)
        self.add_motor(MotorSpec(
            name="XL330 Series",
            manufacturer="Dynamixel",
            model="XL330-M077",
            rated_torque=0.37,
            peak_torque=0.45,
            rated_speed=44,
            max_speed=52,
            rated_power=3.7,
            voltage=5.0,
            current_rated=0.74,
            current_peak=0.90,
            weight=0.018,
            inertia=0.000005,
            price=25
        ))

        self.add_motor(MotorSpec(
            name="XL430 Series",
            manufacturer="Dynamixel",
            model="XL430-W250",
            rated_torque=1.0,
            peak_torque=1.4,
            rated_speed=47,
            max_speed=57,
            rated_power=9.0,
            voltage=11.1,
            current_rated=0.81,
            current_peak=1.26,
            weight=0.057,
            inertia=0.000015,
            price=50
        ))

        self.add_motor(MotorSpec(
            name="XM430 Series",
            manufacturer="Dynamixel",
            model="XM430-W350",
            rated_torque=3.1,
            peak_torque=4.2,
            rated_speed=46,
            max_speed=57,
            rated_power=24.5,
            voltage=11.1,
            current_rated=2.1,
            current_peak=2.9,
            weight=0.082,
            inertia=0.000025,
            price=180
        ))

        self.add_motor(MotorSpec(
            name="XM540 Series",
            manufacturer="Dynamixel",
            model="XM540-W270",
            rated_torque=6.9,
            peak_torque=10.6,
            rated_speed=28,
            max_speed=46,
            rated_power=33.0,
            voltage=11.1,
            current_rated=2.4,
            current_peak=4.5,
            weight=0.165,
            inertia=0.00009,
            price=280
        ))

        # MX-Series
        self.add_motor(MotorSpec(
            name="MX-28 Series",
            manufacturer="Dynamixel",
            model="MX-28AT",
            rated_torque=2.5,
            peak_torque=3.1,
            rated_speed=55,
            max_speed=67,
            rated_power=37,
            voltage=12.0,
            current_rated=1.3,
            current_peak=2.3,
            weight=0.072,
            inertia=0.00002,
            price=200
        ))

        self.add_motor(MotorSpec(
            name="MX-64 Series",
            manufacturer="Dynamixel",
            model="MX-64AT",
            rated_torque=6.0,
            peak_torque=7.3,
            rated_speed=63,
            max_speed=78,
            rated_power=54,
            voltage=12.0,
            current_rated=2.1,
            current_peak=4.1,
            weight=0.135,
            inertia=0.00005,
            price=350
        ))

        self.add_motor(MotorSpec(
            name="MX-106 Series",
            manufacturer="Dynamixel",
            model="MX-106T",
            rated_torque=8.4,
            peak_torque=10.9,
            rated_speed=45,
            max_speed=55,
            rated_power=75,
            voltage=12.0,
            current_rated=4.8,
            current_peak=8.4,
            weight=0.165,
            inertia=0.00008,
            price=550
        ))

        # Pro Series (High Performance)
        self.add_motor(MotorSpec(
            name="H42P Series",
            manufacturer="Dynamixel",
            model="H42P-020-S300-R",
            rated_torque=2.0,
            peak_torque=3.5,
            rated_speed=40,
            max_speed=52,
            rated_power=28.6,
            voltage=24.0,
            current_rated=1.19,
            current_peak=2.08,
            weight=0.340,
            inertia=0.00015,
            price=420
        ))

        self.add_motor(MotorSpec(
            name="H54P Series",
            manufacturer="Dynamixel",
            model="H54P-200-S500-R",
            rated_torque=20.0,
            peak_torque=44.7,
            rated_speed=30,
            max_speed=46,
            rated_power=240,
            voltage=48.0,
            current_rated=5.0,
            current_peak=11.2,
            weight=0.855,
            inertia=0.0008,
            price=1200
        ))

        # ========== STEPPER MOTORS ==========

        # NEMA 17
        self.add_motor(MotorSpec(
            name="NEMA 17 Standard",
            manufacturer="NEMA",
            model="17HS4401",
            rated_torque=0.4,
            peak_torque=0.48,
            rated_speed=400,
            max_speed=1200,
            rated_power=25,
            voltage=12.0,
            current_rated=1.7,
            current_peak=2.5,
            weight=0.280,
            inertia=0.00008,
            price=25
        ))

        self.add_motor(MotorSpec(
            name="NEMA 17 High Torque",
            manufacturer="NEMA",
            model="17HS8401",
            rated_torque=0.59,
            peak_torque=0.72,
            rated_speed=300,
            max_speed=900,
            rated_power=30,
            voltage=12.0,
            current_rated=1.8,
            current_peak=2.8,
            weight=0.350,
            inertia=0.00012,
            price=35
        ))

        # NEMA 23
        self.add_motor(MotorSpec(
            name="NEMA 23 Standard",
            manufacturer="NEMA",
            model="23HS5628",
            rated_torque=1.26,
            peak_torque=1.60,
            rated_speed=350,
            max_speed=1200,
            rated_power=70,
            voltage=24.0,
            current_rated=2.8,
            current_peak=4.2,
            weight=0.550,
            inertia=0.00018,
            price=80
        ))

        self.add_motor(MotorSpec(
            name="NEMA 23 High Torque",
            manufacturer="NEMA",
            model="23HS8430",
            rated_torque=1.9,
            peak_torque=2.5,
            rated_speed=300,
            max_speed=1000,
            rated_power=100,
            voltage=24.0,
            current_rated=2.8,
            current_peak=4.2,
            weight=0.6,
            inertia=0.0002,
            price=150
        ))

        # NEMA 34
        self.add_motor(MotorSpec(
            name="NEMA 34 Standard",
            manufacturer="NEMA",
            model="34HS5460",
            rated_torque=3.0,
            peak_torque=4.0,
            rated_speed=350,
            max_speed=900,
            rated_power=180,
            voltage=48.0,
            current_rated=4.0,
            current_peak=6.0,
            weight=1.4,
            inertia=0.0007,
            price=200
        ))

        self.add_motor(MotorSpec(
            name="NEMA 34 High Torque",
            manufacturer="NEMA",
            model="34HS9820",
            rated_torque=4.5,
            peak_torque=6.0,
            rated_speed=300,
            max_speed=800,
            rated_power=250,
            voltage=48.0,
            current_rated=4.5,
            current_peak=7.0,
            weight=1.8,
            inertia=0.001,
            price=300
        ))

        # NEMA 42
        self.add_motor(MotorSpec(
            name="NEMA 42 Heavy Duty",
            manufacturer="NEMA",
            model="42HS11080",
            rated_torque=8.5,
            peak_torque=12.0,
            rated_speed=250,
            max_speed=600,
            rated_power=400,
            voltage=80.0,
            current_rated=6.0,
            current_peak=10.0,
            weight=3.5,
            inertia=0.003,
            price=500
        ))

        # ========== BRUSHLESS DC MOTORS (MAXON) ==========

        self.add_motor(MotorSpec(
            name="EC 45 Flat",
            manufacturer="Maxon",
            model="EC-45-50W",
            rated_torque=0.134,
            peak_torque=0.536,
            rated_speed=4370,
            max_speed=5500,
            rated_power=50,
            voltage=24.0,
            current_rated=2.42,
            current_peak=9.68,
            weight=0.170,
            inertia=0.000024,
            price=350
        ))

        self.add_motor(MotorSpec(
            name="EC 60 Flat",
            manufacturer="Maxon",
            model="EC-60-100W",
            rated_torque=0.239,
            peak_torque=1.195,
            rated_speed=3180,
            max_speed=4000,
            rated_power=100,
            voltage=24.0,
            current_rated=4.2,
            current_peak=21.0,
            weight=0.300,
            inertia=0.00005,
            price=400
        ))

        self.add_motor(MotorSpec(
            name="EC 90 Flat",
            manufacturer="Maxon",
            model="EC-90-200W",
            rated_torque=0.584,
            peak_torque=3.504,
            rated_speed=3000,
            max_speed=4000,
            rated_power=200,
            voltage=48.0,
            current_rated=4.2,
            current_peak=25.2,
            weight=0.800,
            inertia=0.0002,
            price=800
        ))

        self.add_motor(MotorSpec(
            name="EC-i 40 High Torque",
            manufacturer="Maxon",
            model="EC-i-40-70W",
            rated_torque=0.114,
            peak_torque=0.570,
            rated_speed=5180,
            max_speed=6500,
            rated_power=70,
            voltage=36.0,
            current_rated=2.21,
            current_peak=11.05,
            weight=0.180,
            inertia=0.000026,
            price=480
        ))

        # ========== T-MOTOR (Robotics BLDC) ==========

        self.add_motor(MotorSpec(
            name="GB36 Series",
            manufacturer="T-Motor",
            model="GB36-01",
            rated_torque=0.15,
            peak_torque=0.45,
            rated_speed=4000,
            max_speed=5000,
            rated_power=80,
            voltage=24.0,
            current_rated=3.5,
            current_peak=10.5,
            weight=0.165,
            inertia=0.000022,
            price=180
        ))

        self.add_motor(MotorSpec(
            name="GB54 Series",
            manufacturer="T-Motor",
            model="GB54-02",
            rated_torque=0.35,
            peak_torque=1.05,
            rated_speed=3500,
            max_speed=4500,
            rated_power=150,
            voltage=24.0,
            current_rated=6.5,
            current_peak=19.5,
            weight=0.380,
            inertia=0.00008,
            price=280
        ))

        # ========== ROBOTIS (Other Series) ==========

        self.add_motor(MotorSpec(
            name="AX-12A",
            manufacturer="Robotis",
            model="AX-12A",
            rated_torque=1.5,
            peak_torque=1.8,
            rated_speed=59,
            max_speed=70,
            rated_power=18,
            voltage=12.0,
            current_rated=0.9,
            current_peak=1.5,
            weight=0.055,
            inertia=0.000018,
            price=45
        ))

        self.add_motor(MotorSpec(
            name="AX-18A",
            manufacturer="Robotis",
            model="AX-18A",
            rated_torque=1.8,
            peak_torque=2.2,
            rated_speed=97,
            max_speed=117,
            rated_power=22,
            voltage=12.0,
            current_rated=1.1,
            current_peak=1.8,
            weight=0.055,
            inertia=0.000018,
            price=60
        ))

        # ========== HERKULEX (DongBu Robot) ==========

        self.add_motor(MotorSpec(
            name="DRS-0101",
            manufacturer="Herkulex",
            model="DRS-0101",
            rated_torque=0.95,
            peak_torque=1.2,
            rated_speed=180,
            max_speed=210,
            rated_power=28,
            voltage=7.4,
            current_rated=0.6,
            current_peak=1.0,
            weight=0.0125,
            inertia=0.000008,
            price=35
        ))

        self.add_motor(MotorSpec(
            name="DRS-0201",
            manufacturer="Herkulex",
            model="DRS-0201",
            rated_torque=1.8,
            peak_torque=2.3,
            rated_speed=170,
            max_speed=200,
            rated_power=45,
            voltage=7.4,
            current_rated=0.9,
            current_peak=1.5,
            weight=0.024,
            inertia=0.000012,
            price=55
        ))

        # ========== FAULHABER (Precision Motors) ==========

        self.add_motor(MotorSpec(
            name="Faulhaber 2342",
            manufacturer="Faulhaber",
            model="2342-012CR",
            rated_torque=0.018,
            peak_torque=0.090,
            rated_speed=7500,
            max_speed=9000,
            rated_power=15,
            voltage=12.0,
            current_rated=1.42,
            current_peak=7.1,
            weight=0.052,
            inertia=0.000006,
            price=250
        ))

        self.add_motor(MotorSpec(
            name="Faulhaber 3863",
            manufacturer="Faulhaber",
            model="3863-024CR",
            rated_torque=0.127,
            peak_torque=0.636,
            rated_speed=4600,
            max_speed=6000,
            rated_power=70,
            voltage=24.0,
            current_rated=3.7,
            current_peak=18.5,
            weight=0.340,
            inertia=0.00008,
            price=450
        ))

    def add_motor(self, motor: MotorSpec):
        """Them dong co vao database"""
        self.motor_database.append(motor)

    def select_motors(self, req: LoadRequirement,
                     gear_ratio: float = 50.0,
                     max_results: int = 5) -> List[Dict]:
        """
        Lua chon dong co phu hop

        Args:
            req: Load requirements
            gear_ratio: Ti so truyen (motor/joint)
            max_results: So luong ket qua toi da

        Returns:
            Danh sach dong co phu hop voi diem so
        """
        # Tinh toan yeu cau
        torque_req = self.calculator.calculate_required_torque(req)
        speed_req = self.calculator.calculate_required_speed(req.max_velocity, gear_ratio)
        power_req = self.calculator.calculate_required_power(
            torque_req['continuous_required'], req.max_velocity
        )

        results = []

        for motor in self.motor_database:
            # Tinh moment dong co sau khi qua hop so
            motor_torque_continuous = motor.rated_torque * gear_ratio
            motor_torque_peak = motor.peak_torque * gear_ratio

            # Kiem tra dieu kien
            torque_margin_continuous = (motor_torque_continuous / torque_req['continuous_required'] - 1) * 100
            torque_margin_peak = (motor_torque_peak / torque_req['peak_required'] - 1) * 100
            speed_margin = (motor.max_speed / speed_req - 1) * 100
            power_margin = (motor.rated_power / power_req - 1) * 100

            # Chi chon dong co du manh
            if (motor_torque_continuous >= torque_req['continuous_required'] and
                motor_torque_peak >= torque_req['peak_required'] and
                motor.max_speed >= speed_req):

                # Tinh diem (uu tien dong co vua du, khong qua manh)
                # Diem cao hon neu margin trong khoang 10-50%
                score = 0

                # Torque score (uu tien margin 20-40%)
                if 20 <= torque_margin_continuous <= 40:
                    score += 100
                elif 10 <= torque_margin_continuous <= 60:
                    score += 80
                elif torque_margin_continuous < 10:
                    score += 50
                else:
                    score += 30

                # Speed score
                if 20 <= speed_margin <= 50:
                    score += 50
                elif 10 <= speed_margin <= 70:
                    score += 40
                else:
                    score += 20

                # Power score
                if 15 <= power_margin <= 40:
                    score += 50
                elif power_margin >= 10:
                    score += 30

                # Weight penalty (nhe hon thi tot hon)
                score -= motor.weight * 5

                # Price bonus (re hon thi tot hon)
                if motor.price:
                    score -= motor.price / 100

                results.append({
                    'motor': motor,
                    'score': score,
                    'torque_continuous_available': motor_torque_continuous,
                    'torque_peak_available': motor_torque_peak,
                    'torque_margin_continuous': torque_margin_continuous,
                    'torque_margin_peak': torque_margin_peak,
                    'speed_available': motor.max_speed,
                    'speed_margin': speed_margin,
                    'power_margin': power_margin,
                    'gear_ratio': gear_ratio,
                    'requirements': {
                        'torque_continuous': torque_req['continuous_required'],
                        'torque_peak': torque_req['peak_required'],
                        'speed': speed_req,
                        'power': power_req
                    }
                })

        # Sap xep theo diem
        results.sort(key=lambda x: x['score'], reverse=True)

        return results[:max_results]

    def print_selection_report(self, results: List[Dict], req: LoadRequirement):
        """In bao cao lua chon dong co"""
        if not results:
            print("\nKhong tim thay dong co phu hop!")
            return

        print("\n" + "="*80)
        print("MOTOR SELECTION REPORT")
        print("="*80)

        print("\nLoad Requirements:")
        print(f"  Payload: {req.payload} kg")
        print(f"  Link mass: {req.link_mass} kg")
        print(f"  Link length: {req.link_length} m")
        print(f"  Max velocity: {req.max_velocity} rad/s ({np.rad2deg(req.max_velocity):.1f} deg/s)")
        print(f"  Max acceleration: {req.max_acceleration} rad/s^2")
        print(f"  Safety factor: {req.safety_factor}")
        print(f"  Duty cycle: {req.duty_cycle}")

        print("\nCalculated Requirements:")
        first_result = results[0]['requirements']
        print(f"  Continuous torque: {first_result['torque_continuous']:.2f} Nm")
        print(f"  Peak torque: {first_result['torque_peak']:.2f} Nm")
        print(f"  Motor speed: {first_result['speed']:.1f} RPM")
        print(f"  Power: {first_result['power']:.1f} W")

        print("\n" + "-"*80)
        print("TOP MOTOR RECOMMENDATIONS:")
        print("-"*80)

        for i, result in enumerate(results, 1):
            motor = result['motor']
            print(f"\n#{i}. {motor}")
            print(f"     Score: {result['score']:.1f}")
            print(f"     Gear ratio: {result['gear_ratio']:.1f}:1")
            print(f"     Torque (continuous): {result['torque_continuous_available']:.2f} Nm "
                  f"(margin: +{result['torque_margin_continuous']:.1f}%)")
            print(f"     Torque (peak): {result['torque_peak_available']:.2f} Nm "
                  f"(margin: +{result['torque_margin_peak']:.1f}%)")
            print(f"     Speed: {result['speed_available']:.1f} RPM "
                  f"(margin: +{result['speed_margin']:.1f}%)")
            print(f"     Power: {motor.rated_power:.1f} W "
                  f"(margin: +{result['power_margin']:.1f}%)")
            print(f"     Weight: {motor.weight:.3f} kg")
            if motor.price:
                print(f"     Price: ${motor.price:.2f}")

        print("\n" + "="*80)

    def save_motors_to_json(self, filename: str):
        """Luu database dong co ra file JSON"""
        data = []
        for motor in self.motor_database:
            data.append({
                'name': motor.name,
                'manufacturer': motor.manufacturer,
                'model': motor.model,
                'rated_torque': motor.rated_torque,
                'peak_torque': motor.peak_torque,
                'rated_speed': motor.rated_speed,
                'max_speed': motor.max_speed,
                'rated_power': motor.rated_power,
                'voltage': motor.voltage,
                'current_rated': motor.current_rated,
                'current_peak': motor.current_peak,
                'weight': motor.weight,
                'inertia': motor.inertia,
                'gear_ratio': motor.gear_ratio,
                'price': motor.price
            })

        with open(filename, 'w', encoding='utf-8') as f:
            json.dump(data, f, indent=2)

        print(f"Saved {len(data)} motors to {filename}")

    def load_motors_from_json(self, filename: str):
        """Doc database dong co tu file JSON"""
        with open(filename, 'r', encoding='utf-8') as f:
            data = json.load(f)

        self.motor_database = []
        for item in data:
            motor = MotorSpec(**item)
            self.motor_database.append(motor)

        print(f"Loaded {len(self.motor_database)} motors from {filename}")


# ============================================================================
# EXAMPLE USAGE
# ============================================================================

if __name__ == "__main__":
    print("="*80)
    print("MOTOR SELECTION MODULE - EXAMPLE")
    print("="*80)

    # Example 1: Joint 1 (shoulder) - tai trong lon
    print("\n\nEXAMPLE 1: Joint 1 (Shoulder) - Heavy Load")
    print("-"*80)

    req1 = LoadRequirement(
        payload=5.0,           # 5kg payload
        link_mass=2.0,         # 2kg link
        link_length=0.5,       # 0.5m link
        max_velocity=2.0,      # 2 rad/s (~115 deg/s)
        max_acceleration=5.0,  # 5 rad/s^2
        safety_factor=2.0,
        duty_cycle=0.7
    )

    selector = MotorSelector()
    results = selector.select_motors(req1, gear_ratio=50.0, max_results=3)
    selector.print_selection_report(results, req1)

    # Example 2: Joint 6 (wrist) - tai trong nhe
    print("\n\nEXAMPLE 2: Joint 6 (Wrist) - Light Load")
    print("-"*80)

    req2 = LoadRequirement(
        payload=0.5,           # 0.5kg payload
        link_mass=0.2,         # 0.2kg link
        link_length=0.1,       # 0.1m link
        max_velocity=5.0,      # 5 rad/s (~286 deg/s)
        max_acceleration=10.0, # 10 rad/s^2
        safety_factor=1.5,
        duty_cycle=0.8
    )

    results2 = selector.select_motors(req2, gear_ratio=30.0, max_results=3)
    selector.print_selection_report(results2, req2)

    # Save database
    print("\n\nSaving motor database...")
    selector.save_motors_to_json('motor_database.json')

    print("\n" + "="*80)
    print("EXAMPLE COMPLETED!")
    print("="*80)
