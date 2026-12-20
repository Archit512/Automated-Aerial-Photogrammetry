# Automated Aerial Photogrammetry

## Project Overview
This project flies multiple simulated drones in AirSim to capture images for photogrammetry. It runs two types of survey:
- **Angled survey**: five drones capture images at an angle for 3D reconstruction.
- **Vertical survey**: two drones capture top-down images for mapping and orthophotos.

The Python scripts use AirSim's API to control the drones, capture the images and save them in a folder for each run.

---

## Features
- Multi-drone support for simultaneous surveys.
- Configurable flight parameters such as speed, height, and image spacing.
- Separate folders for angled and vertical images.
- Angled and vertical surveys can run at the same time, in separate threads.
- Survey areas for the angled and combined surveys are read from `survey_areas.csv`.

---

## Prerequisites
1. **AirSim**: Download it from the [AirSim GitHub repository](https://github.com/microsoft/AirSim).
2. **Python**: Install Python 3.8 or later.
3. **Dependencies**: Install the required Python packages:
   ```bash
   pip install -r requirements.txt
   ```

---

## Setting Up AirSimNH
AirSimNH is the pre-built environment the surveys fly in. The copy in this repository leaves out the `.exe` and other large binaries, so download the full environment from the [AirSim releases page](https://github.com/microsoft/AirSim/releases).

1. Copy this repository's `settings.json` to `Documents\AirSim\settings.json`. It defines the seven drones the scripts use.
2. Run `AirSimNH.exe` from the `WindowsNoEditor` folder. If it was already open, restart it to load the new settings.
3. Check that Python can connect:
   ```bash
   python test_connection.py
   ```

### Changing the Drones
If you add or rename vehicles in `settings.json`, update the drone names in the survey scripts to match, along with the flight heights and camera angles. Then run `test_connection.py` again.

---

## Running the Surveys
Angled survey of every area in `survey_areas.csv`:
```bash
python AngledSurvey.py
```

Vertical survey of the area set in the script:
```bash
python VerticalSurvey.py
```

Both surveys at the same time:
```bash
python CombinedSurvey.py
```

---

## Output
Each run creates a timestamped folder:
- `AngledSurvey.py`: `AngledSurveyRun_<date>_<time>/Area_001/`, with one folder per area
- `VerticalSurvey.py`: `VerticalSurvey_<date>_<time>/`
- `CombinedSurvey.py`: `Survey_<date>_<time>/`, with angled and vertical images in separate folders

---

## Troubleshooting
- **Connection Issues**:
  - Ensure AirSimNH is running.
  - Verify the `settings.json` file is correctly configured.
- **Missing Dependencies**:
  - Run `pip install -r requirements.txt` to install missing packages.
- **Simulation Crashes**:
  - Check the AirSim logs in the `Saved\Logs` directory.

---

## License
This project is licensed under the MIT License.