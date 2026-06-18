# Wood Plank Detector

**[Watch the project demo video](https://drive.google.com/file/d/1Wcge7Ca9PGzeUkmgfZrsbWEs0nBwotUV/view?usp=sharing)**

Computer-vision pipeline that detects salvageable wood planks on a worktable, measures them in millimetres, and exports robot pick-up coordinates to CSV.

Uses a webcam, ArUco markers for perspective correction, a Roboflow model for plank detection, and OpenCV for measurement.

## How it works

1. Four ArUco markers (IDs 0-3) define the workspace corners.
2. A homography warp maps the camera image to real-world mm coordinates.
3. The Roboflow model detects planks; `minAreaRect` measures length, width, and angle.
4. Planks above the minimum size thresholds are saved to `data/reusable_planks.csv` with robot-frame XY coordinates.

## Setup

```bash
# Clone
git clone <repo-url>
cd wood-plank-detect

# Create and activate virtualenv
python -m venv .venv
.venv\Scripts\activate   # Windows
# source .venv/bin/activate  # macOS/Linux

# Install dependencies
pip install -r requirements.txt

# Configure environment
cp .env.example .env
# Open .env and fill in ROBOFLOW_API_KEY
```

## Run

```bash
python src/plank_measure_mm.py
```

Controls: `C` = capture frame | `R` = reset camera | `Q` = quit

Output is written to `data/reusable_planks.csv`.

## Environment Variables

| Variable | Description |
|---|---|
| `ROBOFLOW_API_KEY` | API key from roboflow.com |

Copy `.env.example` to `.env` and fill in your key.

## Project Structure

```
wood-plank-detect/
├── data/               # CSV outputs (gitignored)
├── grasshopper/        # Grasshopper definitions for robot integration
├── src/
│   └── plank_measure_mm.py   # Main detection + measurement script
├── .env.example        # Environment variable template
├── requirements.txt
└── README.md
```

## Workspace Configuration

Edit these constants at the top of `src/plank_measure_mm.py` to match your physical setup:

| Constant | Default | Description |
|---|---|---|
| `WORKSPACE_WIDTH_MM` | 770.0 | Physical workspace width |
| `WORKSPACE_HEIGHT_MM` | 540.0 | Physical workspace height |
| `MIN_LENGTH_MM` | 120.0 | Minimum plank length to keep |
| `MIN_WIDTH_MM` | 15.0 | Minimum plank width to keep |
| `Z_HEIGHT_MM` | 26.0 | Fixed Z height for robot pick-up |
