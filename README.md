# Closed-Loop-Factory-Sim

![Closed-Loop Factory Vision Sorter Cover](Photos/Closed_Loop_Factory_Sim_Cover.png)

**Closed-Loop Factory Conveyor Belt Vision Inspection & Physical Simscape Mechatronic Sorter (`96×96` RGB FOMO + Linear Kalman Object Tracking)** — built with MATLAB, Simulink, Simscape, and the **[EdgeImpulse-MATLAB-Simulink-Toolbox](https://github.com/Vikram4405/EdgeImpulse-MATLAB-Simulink-Toolbox)**.

![Flat-Canvas Simulink & Simscape Schematic](Photos/Conveyor_Simulink_Flat_Canvas_Clean.png)

---

## System Overview

Everything executes on a **100% flat Simulink & Simscape schematic (zero hidden subsystems)** coupling live `96×96` RGB computer vision and Edge Impulse C++20 neural inference directly to physical electromechanical and pneumatic actuators:

1. **Closed-Loop `96×96` RGB Overhead Conveyor Camera (`conveyor_camera_source.m` @ 15 FPS)**
   - Renders realistic overhead conveyor frames (`[9216 × 1]` `0xRRGGBB` packed pixels) across 3 industrial classes (`good_part`, `defect_part`, `foreign_object`) plus empty-belt intervals.
   - **Physically coupled to Simscape belt velocity (`Belt_Speed_mps`)**: integrates actual conveyor speed every frame so when an emergency stop brakes the DC motor to `0.00 m/s`, the belt cleats and debris physically freeze under the camera lens.
   - Interactive `Manual Switch` toggles allow live switching between **Auto Mixed Stream (`0`)**, **Good Parts (`1`)**, **Defective Parts (`2`)**, **Foreign Bolt Debris (`3`)**, and **Auto-Clear vs. Hard Safety Latch E-Stop**.

2. **Edge Impulse FOMO + Linear Object Tracking C++ Engine (`EI_Model` + `conveor_belt-cpp-mcu-v1-impulse-#1.zip`)**
   - Runs the trained Edge Impulse **FOMO (MobileNetV2 0.35, `96×96` RGB)** object detection model + **TinyEKF Linear Object Tracking** post-processing (`keep_grace = 3`, `max_observations = 5`, `threshold = 18 px`) directly inside Simulink via C++20 code generation.
   - Displays a **Live `96×96` RGB Camera HUD** with real-time bounding boxes, centroids, persistent `#TrackID` labels, actuation tripwire, and class confidence bars.

3. **Closed-Loop PLC Sorter & Physical Simscape Actuators (`conveyor_sorter_controller.m`)**
   - **`good_part` (Class 3 — Green-teal machined aluminum gear housing):** Pass Gate stays open (`0 mm`), 24 V DC conveyor drive runs smoothly at **`0.850 m/s`**, increments Good Part counter.
   - **`defect_part` (Class 1 — Cracked/overheated red-orange block):** Fires **45 N Pneumatic Solenoid Valve #1**, driving a `0.65 kg` piston against a `375 N/m` return spring + `32 N/(m/s)` pneumatic cushion damper for a critically-damped **`0 → 120.0 mm` reject stroke** into Reject Bin #1.
   - **`foreign_object` (Class 2 — Loose yellow-brass hex bolt debris):** Immediately cuts the 24 V DC motor bus to **`0 V` (dynamic regenerative braking at `-11.5 A`)**, halting the `0.35 kg·m²` conveyor drum from **`0.850 m/s → 0.000 m/s`** and latching **`E_Stop_Alarm`**.

4. **Embedded Code Generation Ready (`9 / 9 Passed` Code Generation Advisor)**
   - Configured for **Embedded Coder (`ert.tlc`, ISO C++17)** with Fixed-Step Backward-Euler local Simscape solvers (`1/60` s), achieving **`9 / 9 Passed (0 Failed, 0 Warning)`** under **MISRA C++:2023 guidelines, Polyspace, and Safety precaution**.

---

## Verified Closed-Loop Telemetry & Dataset Preview

### Closed-Loop Simscape Actuation & Tracking Verification
![Closed-Loop Verification Waveforms](Photos/Conveyor_ClosedLoop_Verification.png)

### Post-Processing Tracking & Tripwire Keyframe
![Post-Processing Tracking Keyframe](Photos/Conveyor_Postprocessing_Keyframe.png)

### Ground-Truth Auto-Labeled Dataset Montage (`96×96` RGB)
![Dataset Montage Preview](Photos/Dataset_Montage_Preview.png)

---

## Repository Structure

```
Closed-Loop-Factory-Sim/
│
├── Edge_Impulse_Model/
│   └── conveor_belt-cpp-mcu-v1-impulse-#1.zip    # Trained Edge Impulse C++ SDK (FOMO 96x96 + Linear Tracking)
│
├── Matlab Files/
│   ├── conveyor_sorter_sim.slx                   # Flat-canvas Simulink + Simscape closed-loop factory sorter
│   ├── conveyor_camera_source.m                  # Closed-loop 96x96 RGB conveyor camera System object
│   ├── conveyor_sorter_controller.m              # PLC sorter & safety E-Stop System object
│   ├── create_conveyor_sorter_simulink.m         # Programmatic Simscape model builder
│   ├── generate_conveyor_fomo_dataset.m          # Auto-labeled FOMO (bounding_boxes.labels) & FOMO-AD generator
│   ├── generate_conveyor_video.m                 # Moving conveyor MP4 & HD post-processing demo generator
│   ├── cleanup_conveyor_model_advisor.m          # Model Advisor port & diagnostic cleanup script
│   ├── fix_code_gen_advisor_9_of_9.m             # 9/9 MISRA C++:2023 Code Generation Advisor configurator
│   └── verify_conveyor_sorter_simulink.m         # End-to-end closed-loop verification suite
│
├── Recordings/
│   ├── Matlab_Video.mp4                          # Full live MATLAB & Simulink closed-loop simulation recording
│   ├── Conveyor_Postprocessing_Visual_Demo.mp4   # 1280x720 HD moving belt + tracking & tripwire actuation video
│   └── Conveyor_Raw_96x96_Stream.mp4             # Raw 96x96 RGB moving belt stream for Edge Impulse Studio
│
├── Dataset/
│   ├── FOMO_Conveyor_Sorter/                     # 180 training + 45 testing PNGs with auto bounding_boxes.labels
│   └── Visual_Anomaly_FOMO_AD/                   # 80 normal + 30 surface-burn/crack/debris anomaly PNGs
│
├── Photos/                                       # High-res schematic, verification waveforms & dataset previews
├── Test_Reports/                                 # Verified Simulink Model Advisor & Code Generation reports
├── .gitignore
└── README.md
```

---

## Edge Impulse Studio Training & Post-Processing Guide

You can either use the pre-trained C++ deployment archive included in [`Edge_Impulse_Model/conveor_belt-cpp-mcu-v1-impulse-#1.zip`](Edge_Impulse_Model/conveor_belt-cpp-mcu-v1-impulse-#1.zip) immediately, or train your own model from scratch in **Edge Impulse Studio** in ~3 minutes using the pre-labeled dataset:

### Step 1 — Generate (or Use) the Pre-Labeled `96×96` RGB Dataset
All `225` object-detection frames (`180` training + `45` testing) are pre-rendered in [`Dataset/FOMO_Conveyor_Sorter/`](Dataset/FOMO_Conveyor_Sorter/) with auto-generated Edge Impulse `bounding_boxes.labels` JSON metadata—**zero manual bounding-box drawing required** (or re-generate anytime in MATLAB via `generate_conveyor_fomo_dataset()`):
- **`good_part`**: Machined green-teal anodized aluminum gear housing $\rightarrow$ *Pass Gate (Main Conveyor)*
- **`defect_part`**: Overheated/cracked red-orange component with dark fracture $\rightarrow$ *Pneumatic Diverter Arm #1 (Reject Bin)*
- **`foreign_object`**: Loose yellow-brass threaded hex bolt debris $\rightarrow$ *Emergency Belt Stop & Safety Alarm*
- **Empty-belt background frames (~6.7%)**: Prevents false-positive triggers when the conveyor is empty.

### Step 2 — Create Project & Upload Auto-Labeled Folders
1. Create a new project in **Edge Impulse Studio** and set **Labeling method** to **`Bounding boxes (object detection)`**.
2. Go to **Data acquisition $\rightarrow$ Upload data**:
   - Set **Upload mode** to **`Select a folder`**, choose `Dataset/FOMO_Conveyor_Sorter/training`, select **`Training`**, and click **Upload data** *(Edge Impulse automatically parses `bounding_boxes.labels` and applies every bounding box!)*.
   - Repeat for `Dataset/FOMO_Conveyor_Sorter/testing` into **`Testing`**.

### Step 3 — Create & Train the FOMO Impulse (`96×96` RGB)
1. Go to **Create impulse**:
   - **Image data**: `96 × 96` px *(Resize mode: `Fit shortest axis` or `Squash`)*
   - **Processing block**: **`Image`** *(Color depth: **`RGB`**)*
   - **Learning block**: **`Object Detection (Images)`**
   - Click **Save Impulse**, then under **Image** click **Save parameters $\rightarrow$ Generate features**.
2. Go to **Object detection**:
   - Choose model: **`FOMO (Faster Objects, More Objects) MobileNetV2 0.35`**
   - Training settings: **`60` training cycles (epochs)**, Learning rate **`0.001`**, Data augmentation **enabled**
   - Click **Save & train** *(achieves >95% F1 precision across all 3 conveyor classes on a `12×12` spatial centroid grid)*.

### Step 4 — Configure Post-Processing (Linear Object Tracking Stabilization)
To turn raw `8`-pixel FOMO grid centroids into **one smooth, persistent `#TrackID` per moving part** along the conveyor belt:
1. Open **Post-processing** (Object tracking) in Edge Impulse Studio and upload [`Recordings/Conveyor_Raw_96x96_Stream.mp4`](Recordings/Conveyor_Raw_96x96_Stream.mp4) to preview continuous belt motion.
2. Select **`Linear Tracking`** (`TinyEKF` Kalman + Exponential Moving Average filter) and apply these conveyor-calibrated parameters:

| Parameter | Value | Purpose |
| :--- | :---: | :--- |
| **Keep grace** | **`3`** | Bridges 1–2 frame dips without leaving ghost IDs after parts exit the right edge |
| **Max. observations** | **`5`** | Smooths 8 px FOMO grid steps into fluid linear conveyor motion |
| **Threshold** *(Euclidean px)* | **`18`** | Links moving centroids (`~2.8 px/frame`) into **one permanent Track ID** across the `96×96` FOV while keeping separate parts (`>30 px` apart) distinct |
| **Learn block `Score threshold`** | **`0.75`** | Suppresses secondary grid cells on elongated bolts so exactly **1 centroid** fires per object |

3. Click **Save**.

### Step 5 — Build C++ Library & Import into Simulink
1. Go to **Deployment $\rightarrow$ C++ library $\rightarrow$ Build** *(Unoptimized `float32` or Quantized `int8` — both are supported)* and download the `.zip`.
2. In Simulink, open `conveyor_sorter_sim.slx`, double-click the **`EI_Model`** block, click **`Browse & Build Edge Impulse .ZIP Model...`**, select your downloaded `.zip`, and press **Run (▶)**!

---

## Quick Start (3 Steps)

1. **Clone this repository & the [EdgeImpulse-MATLAB-Simulink-Toolbox](https://github.com/Vikram4405/EdgeImpulse-MATLAB-Simulink-Toolbox):**
   ```matlab
   addpath('C:\path\to\EdgeImpulse-MATLAB-Simulink-Toolbox\toolbox');
   addpath('C:\path\to\Closed-Loop-Factory-Sim\Matlab Files');
   ```
2. **Compile the Included Edge Impulse FOMO + Tracking C++ `.ZIP`:**
   ```matlab
   ei_import_model('C:\path\to\Closed-Loop-Factory-Sim\Edge_Impulse_Model\conveor_belt-cpp-mcu-v1-impulse-#1.zip');
   ```
3. **Open & Run the Closed-Loop Simscape Factory Sorter:**
   ```matlab
   open_system('conveyor_sorter_sim');
   ```
   Press **Run (▶)** in Simulink to watch the **Live `96×96` RGB Camera HUD** with tracked bounding boxes alongside the real-time Simscape conveyor velocity, dynamic E-Stop braking, and pneumatic diverter stroke on `Scope_Conveyor_ClosedLoop`!
