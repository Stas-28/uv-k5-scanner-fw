name: Build Clean Custom UV-K5 Firmware (V1)

on:
  workflow_dispatch:
  push:
    branches: [ main ]

jobs:
  build-v1:
    runs-on: ubuntu-latest
    steps:
      - name: Загрузить наши файлы
        uses: actions/checkout@v4

      - name: Установить компилятор ARM GCC
        run: |
          sudo apt-get update
          sudo apt-get install -y gcc-arm-none-eabi python3 git

      - name: Скачать минимальный аппаратный скелет UV-K5 V1
        run: |
          URL="https://github.com"
          git clone --depth 1 --recurse-submodules --shallow-submodules "${URL}/DualTachyon/uv-k5-firmware.git" src

      - name: Подключить модуль US8ITA и простое меню
        run: |
          python3 - << 'PY'
          from pathlib import Path
          import re

          pack = Path("app/us8ita_pack.h").read_text(encoding="utf-8", errors="ignore")
          if "stdbool.h" not in pack:
              pack = pack.replace(
                  "#include <stdint.h>",
                  '#include <stdint.h>\n#include <stdbool.h>\n#include "driver/bk4819.h"',
                  1,
              )
          pack = pack.replace("BK4819_REG_40", "(BK4819_REGISTER_t)0x40")
          pack = pack.replace(
              "BK4819_SetFilterBandwidth((BK4819_FilterBandwidth_t)p->rx_bw_enum);",
              "BK4819_SetFilterBandwidth((BK4819_FilterBandwidth_t)p->rx_bw_enum, false);",
          )
          for d in (Path("src"), Path("src/app"), Path("src/ui")):
              d.mkdir(parents=True, exist_ok=True)
              (d / "us8ita_pack.h").write_text(pack, encoding="utf-8")

          if Path("app/us8ita_ui.c").exists():
              ui_src = Path("app/us8ita_ui.c").read_text(encoding="utf-8", errors="ignore")
              ui_src = ui_src.replace("static const uint16_t", "static __attribute__((unused)) const uint16_t")
              ui_src = ui_src.replace("static const char *const", "static __attribute__((unused)) const char *const")
              Path("src/app/us8ita_ui.c").write_text(ui_src, encoding="utf-8")
              mk = Path("src/Makefile")
              mk_txt = mk.read_text(encoding="utf-8", errors="ignore")
              if "app/us8ita_ui.o" not in mk_txt:
                  mk_txt = mk_txt.replace("app/app.o", "app/app.o\nOBJS += app/us8ita_ui.o", 1)
                  mk.write_text(mk_txt, encoding="utf-8")

          # Снимаем программную блокировку F Lock в radio.c
          radio = Path("src/radio.c")
          if radio.exists():
              rtxt = radio.read_text(encoding="utf-8", errors="ignore")
              rtxt = re.sub(
                  r"(gEeprom\.F_LOCK\s*!=\s*F_LOCK_NONE)",
                  "0",
                  rtxt,
              )
              radio.write_text(rtxt, encoding="utf-8")

          # Строка версии US8ITA v1.0 на экране включения
          welcome = Path("src/ui/welcome.c")
          if welcome.exists():
              wtxt = welcome.read_text(encoding="utf-8", errors="ignore")
              wtxt = re.sub(
                  r"(ST7565_BlitFullScreen\s*\(\s*\)\s*;)",
                  r'    memset(gFrameBuffer[4], 0, 128);\n    UI_PrintStringSmallBold("US8ITA v1.0", 0, 127, 4);\n    \1',
                  wtxt,
              )
              welcome.write_text(wtxt, encoding="utf-8")
          PY

      - name: Собрать uv_k5_scanner_v1.bin
        run: |
          cd src
          make -j"$(nproc)" ENABLE_TX_WHEN_AM=1 ENABLE_ALARM=0 ENABLE_AIRCOPY=0
          BIN_FOUND="$(find . -maxdepth 2 -name '*.packed.bin' | head -n 1)"
          if [ -z "$BIN_FOUND" ]; then
            BIN_FOUND="firmware.bin"
          fi
          cp "$BIN_FOUND" ../uv_k5_scanner_v1.bin

      - name: Выгрузить готовый .bin в артефакты
        uses: actions/upload-artifact@v4
        with:
          name: firmware-v1-clean
          path: uv_k5_scanner_v1.bin
