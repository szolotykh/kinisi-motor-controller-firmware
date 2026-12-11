import copy
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("generator", ROOT / "tools/board_config_generator/generator.py")
g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)


class BoardConfigTests(unittest.TestCase):
    def setUp(self):
        self.boards = g.load_boards(ROOT / "boards")
        self.original_v4 = g.select_build_board(self.boards, {"MP_V4"}, "stm32f405vg")
        self.v4 = copy.deepcopy(self.original_v4)

    def test_imu_tracking_is_optional_boolean_and_exact_v4(self):
        self.assertTrue(self.v4['capabilities']['imu_tracking'])
        self.v4['capabilities']['imu_tracking'] = 1
        self.reject(self.v4, 'imu_tracking')
        del self.v4['capabilities']['imu_tracking']
        self.reject(self.v4, 'selector requires')
        del self.v4['capabilities']['feedback_source_selector']
        self.reject(self.v4, 'health requires')
        del self.v4['capabilities']['feedback_source_health']
        self.reject(self.v4, 'IMU mounting requires')
        del self.v4['capabilities']['imu_mounting']
        g.validate(self.v4)
        v3 = copy.deepcopy(next(b for b in self.boards if b['board']['revision'] == '0.3.0'))
        v3['capabilities'] = {'fusion_experiment': False, 'imu_tracking': True}
        self.reject(v3, 'exact v0.4')

    def reject(self, board, message):
        with self.assertRaisesRegex(g.ConfigError, message):
            g.validate(board)

    def test_capabilities_validated_before_requiring_geometry(self):
        for revision in ("0.3.0", "0.4.0"):
            board = copy.deepcopy(next(b for b in self.boards if b["board"]["revision"] == revision))
            board.pop("imu_geometry", None)
            for invalid in ([], None, False, 1, "unsupported"):
                with self.subTest(revision=revision, capabilities=invalid):
                    board["capabilities"] = invalid
                    self.reject(board, "capabilities: expected an object")
        del self.v4["imu_geometry"]
        self.reject(self.v4, "imu_mounting requires imu_geometry")
        self.v4["capabilities"]["imu_mounting"] = False
        g.validate(self.v4)

    def test_current_conversion_requires_valid_reference_and_mirror_ratio(self):
        for key, invalid_values in [('reference_voltage_mv', (0, 1799, 3601, True)),
                                    ('current_mirror_ratio', (0, -1, 65536, 1.5, True))]:
            for value in invalid_values:
                board = copy.deepcopy(self.v4)
                board['motors']['channels'][0]['current_sense'][key] = value
                self.reject(board, key)
            board = copy.deepcopy(self.v4)
            del board['motors']['channels'][0]['current_sense'][key]
            self.reject(board, key)

    def test_generation_is_current_deterministic_and_does_not_rewrite(self):
        g.generate(check=True)
        with tempfile.TemporaryDirectory() as tmp:
            g.generate(output_dir=tmp)
            before = {p.name: (p.read_bytes(), p.stat().st_mtime_ns) for p in Path(tmp).glob("*.h")}
            self.assertEqual(g.generate(output_dir=tmp), [])
            self.assertEqual(before, {p.name: (p.read_bytes(), p.stat().st_mtime_ns) for p in Path(tmp).glob("*.h")})
            header = Path(tmp) / "hw_config.h"
            header.write_text("stale", encoding="utf-8")
            with self.assertRaisesRegex(g.ConfigError, "stale generated board files"):
                g.generate(output_dir=tmp, check=True)
            self.assertEqual(header.read_text(), "stale")

    def test_imu_geometry_flows_from_board_to_macros_and_public_profile(self):
        self.assertEqual(self.v4["imu_geometry"]["underside_center_to_imu_um"], [-15373,26953,2075])
        self.v4["imu_geometry"]["underside_center_to_imu_um"] = [-2200,1350,800]
        g.validate(self.v4)
        boards = [self.v4 if b is self.original_v4 else b for b in self.boards]
        files = g.render(boards)
        mini = [p["imu_geometry"] for p in json.loads(files["board_profiles.json"])["boards"] if "imu_geometry" in p]
        self.assertEqual(mini, [self.v4["imu_geometry"]])
        for axis, value in zip("XYZ", [-2200,1350,800]):
            self.assertIn(f"#define BOARD_UNDERSIDE_CENTER_TO_IMU_{axis}_UM ({value})",files["board_revision.h"])
        for invalid in ([0,1], [True,0,0], [0.5,0,0], [0,0,100001], [0,0,50000], [31098,177,0]):
            self.v4["imu_geometry"]["underside_center_to_imu_um"] = invalid
            self.reject(self.v4,"imu_geometry")

    def test_public_profiles_are_derived_without_wiring_details(self):
        output = g.render(self.boards)
        bundle = json.loads(output["board_profiles.json"])
        self.assertEqual(bundle["schema_version"], 1)
        self.assertEqual(len(bundle["boards"]), 5)
        for board, profile in zip(self.boards, bundle["boards"]):
            self.assertEqual(profile["board"], {k: board["board"][k] for k in ("model", "revision")})
            self.assertEqual(profile["resources"]["motors"], len(board["motors"]["channels"]))
            self.assertEqual(profile["resources"]["encoders"], len(board["encoders"]))
            self.assertEqual(profile["resources"]["gpio"], len(board["gpio"]))
            self.assertEqual(profile["resources"]["status_leds"], len(board["status_leds"]))
            self.assertEqual(profile["capabilities"]["configuration_persistence"],
                             board["board"]["revision"] in ("0.3.1", "0.4.0"))
            keys = set()
            def collect(value):
                if isinstance(value, dict):
                    keys.update(value)
                    for v in value.values(): collect(v)
                elif isinstance(value, list):
                    for v in value: collect(v)
            collect(profile)
            self.assertFalse(keys & {"pin", "bus", "buses", "timer", "peripheral", "mcu", "address",
                                     "build_define", "control_model", "chip_select", "sense_resistor_ohm"})
        v4 = next(p for p in bundle["boards"] if p["board"]["revision"] == "0.4.0")
        self.assertEqual(v4["power"], {"driver_sleep": True, "board_idle": True})
        self.assertEqual(v4["sensors"], {"temperature": [{"id": 0}],
                         "imu": [{"id": 0, "accelerometer": True, "gyroscope": True}]})
        self.assertTrue(all(m["current_sense"] and m["current_limit"] for m in v4["motor_features"]))
        for profile in (p for p in bundle["boards"] if p != v4):
            supported = profile["board"]["revision"] in ("0.3.0", "0.3.1")
            self.assertEqual(profile["power"], {"driver_sleep": supported, "board_idle": supported})
            self.assertEqual(profile["sensors"], {"temperature": [], "imu": []})
            self.assertTrue(all(not m["current_sense"] and not m["current_limit"] for m in profile["motor_features"]))

    def test_idle_mode_requires_driver_sleep_and_explicit_opt_in(self):
        legacy = copy.deepcopy(g.select_build_board(self.boards, {"MP_V2"}, "stm32f405rg"))
        legacy["power"] = {"board_idle": True}
        self.reject(legacy, "requires explicit motor-driver sleep")
        self.v4["power"]["board_idle"] = 1
        self.reject(self.v4, "expected true or false")
        del self.v4["power"]
        g.validate(self.v4)
        self.assertEqual(g.client_profile(self.v4)["power"], {"driver_sleep": True, "board_idle": False})

    def test_nano_keeps_vbus_off_motor_inputs(self):
        nano = copy.deepcopy(g.select_build_board(self.boards, {"MP_V3_1"}, "stm32f405rg"))
        self.assertEqual(nano["board"]["revision"], "0.3.1")
        self.assertEqual(nano["usb_vbus_sense"], "PA9")
        second_input = nano["motors"]["channels"][3]["pwm2"]
        self.assertEqual(second_input, dict(pin="PA10", timer="TIM1", channel=3, complementary=False))
        second_input.update(pin="PA9", channel=2)
        self.reject(nano, "PA9 is reserved by firmware for USB_OTG_FS_VBUS")

    def test_nano_fram_wiring_and_exclusive_pins(self):
        nano = copy.deepcopy(g.select_build_board(self.boards, {"MP_V3_1"}, "stm32f405rg"))
        self.assertEqual(nano["buses"]["private_i2c"],
                         dict(peripheral="I2C1", scl="PB8", sda="PB9", frequency_hz=100000))
        self.assertEqual(nano["fram"], dict(type="FM24CL64B", bus="private_i2c", address=80, capacity_bytes=8192))
        for key, value in (("type", "EEPROM"), ("address", 81), ("capacity_bytes", 8193), ("bus", "J102")):
            board = copy.deepcopy(nano)
            board["fram"][key] = value
            self.reject(board, "fram")
        nano["gpio"][0]["pin"] = "PB9"
        nano["shared_pins"] = [dict(pin="PB9", users=["gpio.0","buses.private_i2c.sda"], reason="GPIO alias")]
        self.reject(nano, "private FRAM bus")

    def test_pwm_options(self):
        for board in g.load_boards(ROOT / "boards"):
            self.assertEqual(g.client_profile(board)["pwm_frequency"],
                             {"default_hz": 100000, "supported_hz": [10000, 20000, 25000, 50000, 100000]})
        for values in ([], [True], [12345], [25000, 25000], [100000, 25000]):
            self.v4["motors"]["supported_pwm_frequencies_hz"] = values
            self.reject(self.v4, "PWM frequencies")

    def test_profile_changes_are_checked_with_headers(self):
        with tempfile.TemporaryDirectory() as tmp:
            g.generate(output_dir=tmp)
            profile = Path(tmp) / "board_profiles.json"
            before = profile.stat().st_mtime_ns
            self.assertEqual(g.generate(output_dir=tmp), [])
            self.assertEqual(profile.stat().st_mtime_ns, before)
            profile.write_text("stale")
            with self.assertRaisesRegex(g.ConfigError, "stale generated board files: board_profiles.json"):
                g.generate(output_dir=tmp, check=True)
            self.assertEqual(profile.read_text(), "stale")

    def test_invalid_input_never_overwrites_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            boards, output = Path(tmp) / "boards", Path(tmp) / "output"
            boards.mkdir(); output.mkdir()
            (boards / "bad.json").write_text('{"schema_version":1,"schema_version":2}')
            (output / "hw_config.h").write_text("keep me")
            with self.assertRaisesRegex(g.ConfigError, "duplicate JSON key"):
                g.generate(boards, output)
            self.assertEqual((output / "hw_config.h").read_text(), "keep me")

    def test_unknown_fields_and_schema_fail(self):
        self.v4["motors"]["channels"][0]["enable"]["complimentary"] = True
        self.reject(self.v4, "unknown fields")
        self.v4 = copy.deepcopy(self.original_v4)
        self.v4["schema_version"] = 2
        self.reject(self.v4, "schema_version")

    def test_strict_boolean_ids_and_frequency(self):
        for value in (0, "false", None):
            board = copy.deepcopy(self.v4)
            board["motors"]["channels"][0]["enable"]["complementary"] = value
            self.reject(board, "true or false")
        self.v4["gpio"][1]["id"] = 0
        self.reject(self.v4, "IDs must be")
        self.v4 = copy.deepcopy(self.original_v4)
        self.v4["motors"]["pwm_frequency_hz"] = 12345
        self.reject(self.v4, "pwm_frequency_hz")

    def test_motor_mode_specific_fields(self):
        self.v4["motors"]["control_model"] = "pwm"
        self.reject(self.v4, "SPI driver/buses")
        self.v4 = copy.deepcopy(self.original_v4)
        del self.v4["motors"]["channels"][0]["enable"]
        self.reject(self.v4, "missing fields")

    def test_unsupported_and_shared_timer_routes_fail(self):
        self.v4["motors"]["channels"][0]["enable"]["complementary"] = True
        self.reject(self.v4, "unsupported timer/pin route")
        self.v4 = copy.deepcopy(self.original_v4)
        self.v4["motors"]["channels"][1]["enable"] = copy.deepcopy(self.v4["motors"]["channels"][0]["enable"])
        self.reject(self.v4, "timer channel already used")
        board = copy.deepcopy(self.boards[2])
        board["encoders"][0].update(timer="TIM8", a="PC6", b="PC7")
        self.reject(board, "timer already used")
        board = copy.deepcopy(self.boards[0])
        board["motors"]["channels"][0]["pwm2"] = dict(pin="PA9", timer="TIM1", channel=2, complementary=False)
        self.reject(board, "same timer")

    def test_legacy_shared_pins_must_be_declared_exactly(self):
        board = copy.deepcopy(self.boards[0])
        del board["shared_pins"]
        self.reject(board, "pin PA2 is shared")
        board = copy.deepcopy(self.boards[0])
        board["shared_pins"][0]["users"].pop()
        self.reject(board, "exactly the conflicting users")
        self.v4["status_leds"][0]["pin"] = "PE14"
        self.reject(self.v4, "pin PE14 is shared")

    def test_bus_reference_and_package(self):
        self.v4["motors"]["driver"]["bus"] = "missing"
        self.reject(self.v4, "unknown bus")
        self.v4 = copy.deepcopy(self.original_v4)
        self.v4["mcu"]["part"] = "STM32F405RGT6"
        self.reject(self.v4, "pin unavailable")

    def test_usb_pins_are_reserved_on_all_boards(self):
        for original in self.boards:
            for pin in ("PA11", "PA12"):
                for resource in ("gpio", "status_leds"):
                    with self.subTest(board=original["board"]["revision"], pin=pin, resource=resource):
                        board = copy.deepcopy(original)
                        board[resource][0]["pin"] = pin
                        self.reject(board, f"pin {pin} is reserved by firmware for USB_OTG_FS")

    def test_usb_pins_cannot_be_used_for_motor_signals(self):
        for pin in ("PA11", "PA12"):
            for signal in ("direction", "disable", "sleep", "fault", "chip_select"):
                with self.subTest(pin=pin, signal=signal):
                    board = copy.deepcopy(self.v4)
                    board["motors"]["channels"][0][signal] = pin
                    self.reject(board, f"motors.0.{signal}: pin {pin} is reserved by firmware for USB_OTG_FS")

    def test_reserved_usb_pins_cannot_be_declared_shared(self):
        for pin in ("PA11", "PA12"):
            with self.subTest(pin=pin):
                board = copy.deepcopy(self.v4)
                board["gpio"][0]["pin"] = pin
                board["status_leds"][0]["pin"] = pin
                board["shared_pins"] = [{
                    "pin": pin, "users": ["gpio.0", "status_leds.0"],
                    "reason": "Attempt to reuse a firmware-reserved USB pin."
                }]
                self.reject(board, f"pin {pin} is reserved by firmware for USB_OTG_FS")

    def test_current_settings_and_public_options(self):
        limit = self.v4["motors"]["channels"][0]["hardware_current_limit"]
        for threshold in (4000, 5400, 6500, 7000):
            limit.update(enabled=False, threshold_ma=threshold)
            g.validate(self.v4)
        options = g.client_profile(self.v4)['motor_features'][0]['current_limit_options']
        self.assertEqual(options, dict(type='discrete', supported_thresholds_ma=[4000, 5400, 6500, 7000], can_disable=True))
        limit['can_disable'] = False
        self.reject(self.v4, 'disabling is not allowed')
        limit['enabled'] = True
        g.validate(self.v4)
        limit['can_disable'] = 'yes'
        self.reject(self.v4, 'can_disable')

    def test_current_sense_type_is_required(self):
        del self.v4["motors"]["channels"][0]["current_sense"]["type"]
        self.reject(self.v4, "current_sense: missing field 'type'")

    def test_overcurrent_protection_schema(self):
        del self.v4["motors"]["channels"][0]["overcurrent_protection"]
        self.reject(self.v4, "missing fields.*overcurrent_protection")
        for value, message in ((None, "expected an object"), ({}, "missing fields"),
                               ({"mode": "latched_shutdown"}, "missing fields.*supported_modes"),
                               ({"supported_modes": ["latched_shutdown"]}, "missing fields.*mode")):
            with self.subTest(value=value):
                board = copy.deepcopy(self.original_v4)
                board["motors"]["channels"][0]["overcurrent_protection"] = value
                self.reject(board, "overcurrent_protection: " + message)
        board = copy.deepcopy(self.original_v4)
        board["motors"]["channels"][0]["overcurrent_protection"]["enabled"] = True
        self.reject(board, "overcurrent_protection: unknown fields.*enabled")

    def test_invalid_overcurrent_supported_modes_fail(self):
        for modes in (None, {}, "latched_shutdown", [], [None], [True], [0], [[]],
                      ["unknown"], ["latched_shutdown", "latched_shutdown"],
                      list(g.DRV8873_OVERCURRENT_MODES) + ["unknown"]):
            with self.subTest(modes=modes):
                board = copy.deepcopy(self.v4)
                board["motors"]["channels"][0]["overcurrent_protection"]["supported_modes"] = modes
                self.reject(board, "overcurrent_protection.supported_modes:")

    def test_overcurrent_mode_must_be_supported(self):
        self.v4["motors"]["channels"][0]["overcurrent_protection"]["supported_modes"] = ["automatic_retry"]
        self.reject(self.v4, "overcurrent_protection.mode: must be listed in supported_modes")

    def test_invalid_or_unimplemented_overcurrent_modes_fail(self):
        for mode in (None, True, 0, [], {}, "unknown", "LATCHED_SHUTDOWN"):
            with self.subTest(mode=mode):
                board = copy.deepcopy(self.v4)
                board["motors"]["channels"][0]["overcurrent_protection"]["mode"] = mode
                self.reject(board, "overcurrent_protection.mode: unsupported DRV8873S mode")
        for mode in ("automatic_retry", "report_only", "disabled"):
            with self.subTest(mode=mode):
                board = copy.deepcopy(self.v4)
                board["motors"]["channels"][0]["overcurrent_protection"]["mode"] = mode
                self.reject(board, "overcurrent_protection: only the latched_shutdown factory default")

    def test_current_limit_supported_thresholds_are_required(self):
        del self.v4["motors"]["channels"][0]["hardware_current_limit"]["supported_thresholds_ma"]
        self.reject(self.v4, "missing fields.*supported_thresholds_ma")

    def test_invalid_current_limit_supported_thresholds_fail(self):
        for values in (None, "6500", {}, [], [4000, 5400, 6500, 7000, 8000],
                       [True, 6500], [6500.0], ["6500"], [[6500]], [0, 6500],
                       [6500, 65536], [6500, 8000], [6500, 6500], [7000, 6500]):
            with self.subTest(values=values):
                board = copy.deepcopy(self.v4)
                board["motors"]["channels"][0]["hardware_current_limit"]["supported_thresholds_ma"] = values
                self.reject(board, "hardware_current_limit.supported_thresholds_ma:")

    def test_selected_current_limit_must_be_supported(self):
        self.v4["motors"]["channels"][0]["hardware_current_limit"]["supported_thresholds_ma"] = [4000, 5400, 7000]
        self.reject(self.v4, "threshold_ma: must be listed in supported_thresholds_ma")

    def test_unsupported_current_sense_types_fail(self):
        for kind in ("i2c", "spi", "ADC", "", None, True, 1, {}):
            with self.subTest(kind=kind):
                board = copy.deepcopy(self.v4)
                board["motors"]["channels"][0]["current_sense"]["type"] = kind
                self.reject(board, "current_sense.type: unsupported type")
        self.v4["motors"]["channels"][0]["current_sense"] = {
            "type": "i2c", "device": "motor_current_sensor", "channel": 0
        }
        self.reject(self.v4, "current_sense.type: unsupported type")

    def test_adc_current_sense_requires_adc_fields(self):
        sense = self.v4["motors"]["channels"][0]["current_sense"]
        del sense["pin"]
        self.reject(self.v4, "missing fields.*pin")
        sense["pin"] = "PE0"
        self.reject(self.v4, "ADC-capable pin")
        sense["pin"] = "PC4"
        sense["device"] = "motor_current_sensor"
        self.reject(self.v4, "unknown fields.*device")

    def test_build_selection_checks_mcu_and_conflicting_defines(self):
        self.assertEqual(g.select_build_board(self.boards, set(), "stm32f405rg")["board"]["revision"], "0.3.0")
        for board in self.boards:
            self.assertIs(g.select_build_board(self.boards, {board["board"]["build_define"]}, board["mcu"]["part"]), board)
        for defines, mcu, message in [({"MP_V1", "MP_V4"}, "stm32f405vg", "exactly one"),
                                      ({"MP_V9"}, "stm32f405vg", "Unsupported"),
                                      ({"MP_V4"}, "stm32f405rg", "needs STM32F405VGT6")]:
            with self.assertRaisesRegex(g.ConfigError, message):
                g.select_build_board(self.boards, defines, mcu)

    def test_multiple_status_leds_and_driver_slew_render(self):
        self.v4["status_leds"].append(dict(id=1, pin="PE0", active_low=True))
        self.v4["motors"]["driver"]["slew_rate_v_per_us"] = 10.8
        g.validate(self.v4)
        output = g.render([self.v4])["hw_config.h"]
        self.assertIn("#define NUMBER_STATUS_LEDS 2", output)
        self.assertIn(".activeLow = true", output)
        self.assertIn("#define DRV8873_SLEW_RATE_BITS 4U", output)

    def test_duplicate_board_identity_or_selector_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            for i, board in enumerate(self.boards):
                (Path(tmp) / f"{i}.json").write_text(json.dumps(board))
            (Path(tmp) / "copy.json").write_text(json.dumps(self.original_v4))
            with self.assertRaisesRegex(g.ConfigError, "duplicate board.build_define"):
                g.load_boards(tmp)
            board = copy.deepcopy(self.original_v4)
            board["board"]["build_define"] = "MP_V5"
            (Path(tmp) / "copy.json").write_text(json.dumps(board))
            with self.assertRaisesRegex(g.ConfigError, "duplicate board model/revision"):
                g.load_boards(tmp)

    def test_imu_sensor_validation(self):
        for key, value, message in (
                ("type", "unknown", "unsupported sensor"),
                ("bus", "missing", "unknown bus"),
                ("bus", "motor_spi", "requires SPI2"),
                ("bus", "sensor_i2c", "requires SPI2"),
                ("accel_chip_select", "PD12", "pin PD12 is shared"),
                ("gyro_chip_select", "PA11", "reserved by firmware"),
                ("accel_interrupt", "PD99", "invalid pin"),
                ("gyro_interrupt", "PD10", "pin PD10 is shared"),
                ("id", 1, "IDs must be")):
            with self.subTest(key=key, value=value):
                board = copy.deepcopy(self.v4)
                board["imu_sensors"][0][key] = value
                self.reject(board, message)
        del self.v4["imu_sensors"][0]["accel_chip_select"]
        self.reject(self.v4, "missing fields.*accel_chip_select")

    def test_imu_bus_and_optional_presence(self):
        board = copy.deepcopy(self.v4)
        board["buses"]["imu_spi"]["mosi"] = "PB15"
        self.reject(board, "supported SPI routes")
        board = copy.deepcopy(self.v4)
        board["imu_sensors"] = []
        self.reject(board, "unused bus definition")
        del board["buses"]["imu_spi"]
        g.validate(board)
        self.assertIn("#define NUMBER_IMU_SENSORS 0", g.render([board])["hw_config.h"])
        del board["imu_sensors"]
        g.validate(board)

    def test_temperature_sensor_validation(self):
        for key, value, message in (
                ("type", "TMP117", "unsupported sensor"),
                ("bus", "missing", "unknown bus"),
                ("bus", "motor_spi", "requires I2C3"),
                ("address", 0x90, "expected integer"),
                ("address", 0x47, "expected integer"),
                ("address", True, "expected integer"),
                ("id", 1, "IDs must be")):
            with self.subTest(key=key, value=value):
                board = copy.deepcopy(self.v4)
                board["temperature_sensors"][0][key] = value
                self.reject(board, message)
        self.v4["temperature_sensors"].append(dict(id=1, type="TMP102", bus="sensor_i2c", address=0x48))
        self.reject(self.v4, "duplicate I2C address")
        self.v4["temperature_sensors"][1]["address"] = 0x49
        g.validate(self.v4)
        self.assertIn("#define NUMBER_TEMPERATURE_SENSORS 2", g.render([self.v4])["hw_config.h"])

    def test_temperature_bus_validation(self):
        for key, value, message in (("sda", "PB11", "supported I2C route"),
                                    ("frequency_hz", 400000, "expected integer")):
            board = copy.deepcopy(self.v4)
            board["buses"]["sensor_i2c"][key] = value
            self.reject(board, message)
        self.v4["motors"]["driver"]["bus"] = "sensor_i2c"
        self.reject(self.v4, "requires SPI3")
        self.v4 = copy.deepcopy(self.original_v4)
        self.v4["buses"]["second_i2c"] = copy.deepcopy(self.v4["buses"]["sensor_i2c"])
        self.reject(self.v4, "peripheral already used")
        self.v4 = copy.deepcopy(self.original_v4)
        self.v4["gpio"][0]["pin"] = "PA8"
        self.reject(self.v4, "pin PA8 is shared")

    def test_boards_without_temperature_sensor(self):
        for sensor_list in ([], None):
            board = copy.deepcopy(self.v4)
            if sensor_list is None:
                del board["temperature_sensors"]
            else:
                board["temperature_sensors"] = sensor_list
            g.validate(board)  # FRAM still uses I2C3 after removing TMP102.
            del board["fram"]
            self.reject(board, "unused bus definition")
            del board["buses"]["sensor_i2c"]
            g.validate(board)
            self.assertIn("#define NUMBER_TEMPERATURE_SENSORS 0", g.render([board])["hw_config.h"])


if __name__ == "__main__":
    unittest.main()
