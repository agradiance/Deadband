# Deadband dashboard

Live view, logging and CSV export for the  deadband experiment
(FastHTML + MonsterUI). The dashboard is the robot's WiFi client: it saves every
line the robot sends to `../data/session_YYYYMMDD_HHMMSS.csv` as it arrives.

## One-off setup (with internet)
```
cd Deadband
venv\Scripts\activate
pip install -r dashboard\requirements.txt
cd dashboard
python fetch_assets.py          # downloads CSS/JS so the page works without internet
```

## Each experiment
1. Upload the firmware, unplug USB, switch the robot on.
2. Close the Processing DigitalTwin (the robot accepts one client at a time).
3. Join the WiFi network `myAP` (password `mrPassword`).
4. `cd Deadband\dashboard` then `python main.py`
5. Open http://localhost:5001, wait for **Connected**, then press the robot's button.
6. When it says **Experiment complete**, use **Export**.

## Try it without the robot
```
python fake_robot.py                                   (terminal 1)
python main.py --robot 127.0.0.1 --robot-port 8080     (terminal 2)
```
The fake robot sends made-up numbers. Never use them as results.

## Files
| File | Purpose |
|---|---|
| `main.py` | pages, live panels (htmx polling), CSV export routes |
| `robot_link.py` | background TCP connection, reconnects, writes the session CSV |
| `analysis.py` | per-trial moving/still, thresholds, line fit, summary CSV |
| `assets.py`, `fetch_assets.py` | offline copies of the page's CSS/JS |
| `fake_robot.py` | test server that imitates the firmware's output |

The live "moving" rule is the same as the robot's (>= 3 encoder counts in the
last half of a trial). The raw session CSV is unchanged robot output, so you can
analyse it with other rules in Colab.
