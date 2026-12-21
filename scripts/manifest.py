# Escribe el manifiesto de ESP Web Tools con la versión del firmware.
import json, os, re, sys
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
        ] + ([{"path": "map.bin", "offset": 0x310000}]   # partición «map» (firmware/partitions.csv)
             if os.path.exists(os.path.join(os.path.dirname(out), "map.bin")) else []),
    }],
}
json.dump(manifest, open(out, "w"), indent=2)
print("manifest", version)
