"""Shared paths and constants for the efficiency comparison (dragon vs orochi_hx)."""
import os

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))           # misc/efficiency_comparison_test
OROCHI_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "../../.."))  # robots/orochi_hx
DRAGON_DIR = os.path.abspath(os.path.join(OROCHI_DIR, "../dragon"))
DATA_DIR = os.path.join(OUT_DIR, "data")                            # intermediate json outputs

MOTOR_TEST_DIR = os.path.join(OROCHI_DIR, "logs/motor_test")
OROCHI_MOTOR_TEST = os.path.join(MOTOR_TEST_DIR, "20261111_at2814kv900_air40a_90453wing9inch")
DRAGON_MOTOR_TEST = os.path.join(MOTOR_TEST_DIR, "211216_70mm_12propeller_ESCTmotor60A_FPS_sensor")
OROCHI_HOVER_BAG = os.path.join(OROCHI_DIR, "logs/1029/orochi_hx_2026-10-26-18-52-37.bag")

G = 9.80665

# Battery: 6S 1300 mAh x 8 (2 per link), all in parallel
BAT_CELL = 6
BAT_NUM = 8
BAT_CAPACITY_AH = 1.3
PACK_CAPACITY_AH = BAT_NUM * BAT_CAPACITY_AH  # 10.4 Ah
BAT_MASS_PER_LINK = 2 * 0.223                 # [kg] two 0.223 kg batteries per link (dragon)
BAT_MASS_TOTAL = 4 * BAT_MASS_PER_LINK        # 1.784 kg

V_START = 25.2
V_END = 21.2
V_LIST = [25.2, 24.2, 23.2, 22.2, 21.2]

# cell voltage <-> SoC table, same as aerial_robot_control/include/aerial_robot_control/flight_navigation.h
SOC_TABLE = [0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100]
CELL_OCV_TABLE = [3.209, 3.683, 3.747, 3.791, 3.812, 3.839, 3.883, 3.936, 3.999, 4.085, 4.2]

# Battery.yaml (internal resistance R = bat_resistance_voltage_rate * V + bat_resistance)
BATTERY_YAML = {
    "dragon": os.path.join(DRAGON_DIR, "config/quad/v1_5_202601/Battery.yaml"),
    "orochi_hx": os.path.join(OROCHI_DIR, "config/quad/full_nlopt_202612/Battery.yaml"),
}

# URDF used for mass
URDF = {
    "dragon_bat": os.path.join(DRAGON_DIR, "robots/quad/v1_5_202601.urdf.xacro"),
    "dragon_no_bat": os.path.join(DRAGON_DIR, "robots/quad/v1_5_202601_no_bat.urdf.xacro"),
    "orochi_hx": os.path.join(OROCHI_DIR, "robots/quad/full_nlopt_202612/robot.urdf.xacro"),
}
