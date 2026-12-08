import importlib.util
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location(
    "prepare", Path(__file__).resolve().parents[1] / "tools/prepare.py")
prepare = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prepare)

class AnchorTests(unittest.TestCase):
    def test_exact(self):
        self.assertEqual(prepare.replace_once("a\nb\nc", "b", "B"), "a\nB\nc")
    def test_missing(self):
        with self.assertRaises(ValueError):
            prepare.replace_once("a", "b", "B")
    def test_duplicate(self):
        with self.assertRaises(ValueError):
            prepare.replace_once("b b", "b", "B")

class ReviewInvariantTests(unittest.TestCase):
    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.cmake = "pico_enable_stdio_uart(debugprobe 0)\npico_enable_stdio_usb(debugprobe 0)\n"
        self.cmake += (
            "target_compile_definitions(debugprobe PRIVATE\n"
            "    PICO_USB_RESET_SUPPORT_RESET_TO_FLASH_BOOT=0\n"
            "    PICO_USB_RESET_SUPPORT_RESET_TO_BOOTSEL=1\n)\n"
        )
        self.descriptor = (
            "CDC_FUNC_DESC_ABSTRACT_CONTROL_MANAGEMENT, 0x02,\n"
            "uint8_t const desc_configuration[] = {\n"
            "    PICOSPECTRE_CDC_DESCRIPTOR(ITF_NUM_CDC_COM, 6),\n};\n"
        )
        self.write("CMakeLists.txt", self.cmake)
        self.write("boards/picospectre_geek.h", "#define PICOSPECTRE_GEEK\n")
        self.main = (prepare.ROOT / "overlay/transport_main.c").read_text(encoding="utf-8")
        self.write("src/main.c", self.main)
        self.write("src/usb_descriptors.c", self.descriptor)

    def write(self, name, text):
        target = self.root / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8")

    def test_valid_generated_invariants(self):
        prepare.check_review_invariants(self.root)

    def test_reenable_stdio_after_disable(self):
        for backend in ("uart", "usb"):
            with self.subTest(backend=backend):
                self.write("CMakeLists.txt", self.cmake +
                           f"PICO_ENABLE_STDIO_{backend.upper()} (debugprobe 1)\n")
                with self.assertRaisesRegex(ValueError, f"stdio {backend}"):
                    prepare.check_review_invariants(self.root)

    def test_default_uart_with_spaced_directive(self):
        self.write("boards/picospectre_geek.h", "  # define PICO_DEFAULT_UART_TX_PIN 4\n")
        with self.assertRaisesRegex(ValueError, "board must not declare"):
            prepare.check_review_invariants(self.root)

    def test_default_uart_from_cmake(self):
        self.write("CMakeLists.txt", self.cmake +
                   "target_compile_definitions(debugprobe PRIVATE PICO_DEFAULT_UART=1)\n")
        with self.assertRaisesRegex(ValueError, "CMake must not define"):
            prepare.check_review_invariants(self.root)

    def test_advertised_break_is_rejected(self):
        self.write("src/usb_descriptors.c", self.descriptor.replace("0x02", "0x06"))
        with self.assertRaisesRegex(ValueError, "CDC ACM descriptor"):
            prepare.check_review_invariants(self.root)

    def test_offline_park_requires_lcd_override(self):
        for unsafe in (
            self.main.replace("if (offline_only || watchdog_enable_caused_reboot())",
                              "if (watchdog_enable_caused_reboot())"),
            self.main.replace("        ps_lcd_emergency_park();\n        park();",
                              "        park();"),
        ):
            with self.subTest(unsafe=unsafe != self.main):
                self.assertNotEqual(unsafe, self.main)
                self.write("src/main.c", unsafe)
                with self.assertRaisesRegex(ValueError, "LCD emergency park"):
                    prepare.check_review_invariants(self.root)

    def test_unsafe_usb_reset_modes_are_rejected(self):
        flash = "PICO_USB_RESET_SUPPORT_RESET_TO_FLASH_BOOT"
        bootsel = "PICO_USB_RESET_SUPPORT_RESET_TO_BOOTSEL"
        for macro, replacement in (
            (flash, self.cmake.replace(f"{flash}=0", f"{flash}=1")),
            (flash, self.cmake.replace(f"{flash}=0", "")),
            (flash, self.cmake.replace(f"{flash}=0", f"# {flash}=0")),
            (flash, self.cmake.replace("definitions(debugprobe", "definitions(other")),
            (flash, self.cmake + f"target_compile_definitions(debugprobe PRIVATE {flash}=1)\n"),
            (bootsel, self.cmake.replace(f"{bootsel}=1", f"{bootsel}=0")),
        ):
            with self.subTest(macro=macro, cmake=replacement):
                self.write("CMakeLists.txt", replacement)
                with self.assertRaisesRegex(ValueError, macro):
                    prepare.check_review_invariants(self.root)


if __name__ == "__main__":
    unittest.main()
