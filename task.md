Design a modern, professional desktop dashboard UI/UX for a medical rehabilitation device calibration application. The interface is intended for engineers performing systematic calibration of a robotic rehabilitation device. The design should be clean, minimal, intuitive, and suitable for a clinical engineering environment.

Canvas Size:
- 1920 × 1080 (Desktop)
- Light theme
- Card-based layout
- White/light gray background
- Blue primary accent
- Green for success
- Orange for warnings
- Red for errors
- Rounded corners (10–12 px)
- Soft shadows
- Modern typography (Inter, SF Pro, or Segoe UI)
- Large readable text
- Minimal clutter with clear information hierarchy

------------------------------------------------------------
HEADER
------------------------------------------------------------

Top-left:
Title:
"Systematic Calibration"

Subtitle:
"Motor • Encoder • Sensor Validation"

Top-right:
Display compact status chips:
• Device Connected (Green)
• Motor Connected (Green)
• Encoder Connected (Green)
• Current Frame Rate (e.g., 60 Hz)

------------------------------------------------------------
MAIN LAYOUT
------------------------------------------------------------

Create a responsive three-column dashboard.

LEFT PANEL (25%)
CENTER PANEL (45%)
RIGHT PANEL (30%)

------------------------------------------------------------
LEFT PANEL – LIVE DEVICE STATUS
------------------------------------------------------------

Card Title:
"Live Encoder Values"

Display three large digital readouts updating in real time:

Encoder 1
245.36°

Encoder 2
128.91°

Encoder 3
87.52°

Each value should be displayed inside modern cards.

Color coding:
Green = Connected
Orange = Updating
Red = Error

Below encoder values display:

Motor Position
Target Position
Motor Speed (RPM)
PWM Output
Motor Current (A)

Display each inside compact information cards.

------------------------------------------------------------
CENTER PANEL – CALIBRATION CONTROL
------------------------------------------------------------

Large card titled:

"Calibration Control"

Initially show only one large primary button.

[ START ANALYSIS ]

Blue filled button.

After Start Analysis is pressed:

Disable all controls.

Automatically execute the calibration sequence.

Display current operation.

Example:

Current Process:
Random Position Calibration

Status:
Running...

Elapsed Time:
23 / 60 sec

Remaining:
37 sec

Display a large circular countdown timer.

Below timer display:

Current Target Angle

245°

Current Motor Angle

244.4°

Current Error

0.6°

------------------------------------------------------------
AUTOMATIC CALIBRATION WORKFLOW
------------------------------------------------------------

Display a live workflow tracker with checkmarks.

✓ Device Connected

✓ Encoder Initialized

✓ Random Calibration Started

✓ Random Position Moving

✓ Data Logging

✓ Random Calibration Completed

✓ Saving CSV

✓ Motor Reset

✓ Incremental Calibration Started

✓ Incremental Sweep Running

✓ Maximum Angle Reached

✓ Saving CSV

✓ Calibration Completed

The tracker should automatically update as the calibration progresses.

------------------------------------------------------------
RIGHT PANEL – PERFORMANCE SUMMARY
------------------------------------------------------------

Instead of line graphs, use compact metric cards.

Cards should include:

Maximum Error
0.42°

Average Error
0.16°

Minimum Error
0.02°

Repeatability
99.8%

Encoder Stability

Horizontal progress bar

Motor Stability

Horizontal progress bar

Signal Quality

Horizontal progress bar

Samples Collected

3520

------------------------------------------------------------
BOTTOM SECTION
------------------------------------------------------------

Display three compact progress cards.

Random Calibration

Progress Bar
100%

Incremental Calibration

Progress Bar
60%

Saving Results

Progress Bar
30%

------------------------------------------------------------
ACTIVITY LOG
------------------------------------------------------------

Full-width card at the bottom.

Title:
"Live Activity Log"

Display a continuously updating scrolling log.

Example:

08:10:23
Device Connected

08:10:25
Encoder Initialized

08:10:31
Target Angle: 245°

08:10:33
Encoder Logged

08:10:40
Target Angle: 120°

08:10:42
Encoder Logged

08:11:30
Random Calibration Completed

08:11:31
Saving CSV

08:11:35
Incremental Calibration Started

Newest entries should always appear at the top.

------------------------------------------------------------
AUTOMATIC PROCESS
------------------------------------------------------------

The application should require only ONE user action.

User presses:

START ANALYSIS

Everything else runs automatically.

Sequence:

Initialize Motor

↓

Initialize Encoders

↓

Random Position Calibration

↓

Generate Random Angle

↓

Move Motor

↓

Log Encoder Data

↓

Repeat for 60 Seconds

↓

Automatically Save Random Calibration CSV

↓

Stop Motor

↓

Reset Position

↓

Start Incremental Calibration

↓

Move from Minimum Angle to Maximum Angle

↓

Continuously Log Data

↓

Automatically Save Incremental Calibration CSV

↓

Stop Motor

↓

Return to Home Position

↓

Display Calibration Completed

------------------------------------------------------------
COMPLETION SCREEN
------------------------------------------------------------

When calibration finishes, replace the Start button with a large green success card.

✔ Calibration Completed Successfully

Display three buttons:

Export CSV

View Report

Run Again

------------------------------------------------------------
UX REQUIREMENTS
------------------------------------------------------------

• The interface should clearly guide the user through the calibration process.
• The workflow should always indicate the current step.
• Real-time values should update smoothly.
• Progress should be easy to understand at a glance.
• Use status chips, progress bars, and metric cards instead of complex charts wherever possible.
• Make the dashboard feel like premium industrial software used in medical devices.
• Follow a clean, professional aesthetic similar to Tesla Service Dashboard, Siemens Industrial HMI, NI LabVIEW NXG, and modern medical engineering software.
• The final UI should be visually balanced, spacious, intuitive, and suitable for engineers performing calibration and diagnostics.


