# Датасет `hand_walk` (полный круг по трассе)

Записан 21.12.2026 ручной прокаткой робота в режиме `HOLD` по реальной трассе (включая старт/зелёную зону, блики ламп, жёлтые полосы торможения, повороты, сужения, блоки стройки и парковку).

- **`hand_walk.mp4`** (`697` кадров, `640×480`, `6 fps`, `16 МБ`) — готовое видео для интерактивного подбора порогов.
- **`hand_walk.tgz`** (`36 МБ`) — полный архив:
  - `hand_walk/raw/0001..0697.jpg` — сырые кадры с `/camera/image_raw`;
  - `hand_walk/scans/0001..0515.npz` — сканы лидара `/scan` (`ranges`, `angle_min`, `angle_inc`, `rmin`, `rmax`);
  - `hand_walk/meta.jsonl` — временные метки кадров и сканов.

## Как настроить пороги линий по датасету

```bash
python3 tools/tune_lane.py --video datasets/hand_walk/hand_walk.mp4 --output lane_thresholds.yaml
```

- `Space` — заморозить/возобновить кадр (удобно на поворотах).
- `S` — сохранить параметры в `lane_thresholds.yaml`.
- `R` — сбросить ползунки, `Q` / `Esc` — выход.

## Как распаковать полный архив

```bash
tar -xzf datasets/hand_walk/hand_walk.tgz -C datasets/
```
