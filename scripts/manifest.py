# Escribe el manifiesto de ESP Web Tools con la versión del firmware.
import json, re, sys
ui_h, out = sys.argv[1], sys.argv[2]
version = re.search(r'#define FW_VERSION "([^"]+)"', open(ui_h, encoding='utf-8').read()).group(1)
manifest = {
    "name": "AIRLAB Cockpit",
    "version": version,
    "new_install_prompt_erase": True,
    "builds": [{
        "chipFamily": "ESP32-S3",
        "parts": [
            {"path": "bootloader.bin", "offset": 0},
            {"path": "partitions.bin", "offset": 32768},
            {"path": "boot_app0.bin", "offset": 57344},
            {"path": "firmware.bin", "offset": 65536},
        ],
    }],
}
json.dump(manifest, open(out, "w"), indent=2)
print("manifest", version)
