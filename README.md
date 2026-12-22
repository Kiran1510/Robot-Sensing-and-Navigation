# Robot Sensing and Navigation

Some of the work I did for the **EECE5554 - Robot Sensing and Navigation** course at Northeastern University.

## Course Overview

This repository contains my approach to projects involving, among several other things, writing Python drivers in ROS2 for various sensors and navigation systems used in robotics, including GPS, RTK GPS, IMU sensors, and ROS2 implementations. Labs 1-5 each include a PDF report with the analysis and results.

## Repository Structure

### Lab Assignments

- **Lab 0: ROS/Linux/Git Basics**
  - Introduction to ROS2, Linux environment, and version control with Git

- **Lab 1: GPS BU-353N**
  - GPS data collection and analysis using the BU-353N sensor
  - Position accuracy evaluation and error characterization
  - Statistical analysis of stationary and moving data
  - **[Lab Report (PDF)](Lab%201%20GPS%20BU-353N/Lab%201%20Report.pdf)** - Detailed quiz responses with error analysis and visualization
  - Revised December 2026: the report date was corrected to 2025; the original submission is in the repository history.

- **Lab 2: RTK GPS**
  - Real-Time Kinematic (RTK) GPS positioning
  - Stationary spread about the mean position (RMS): 0.26 m in open sky vs. 2.18 m occluded; walking path: 0.13 m RMS from a straight-line fit. The RTK data came from the course's receiver emulator
  - Analysis of stationary and moving RTK data
  - Comparison between standard GPS and RTK performance
  - **[Lab Report (PDF)](Lab%202%20RTK%20GPS/Lab%202%20Report.pdf)** - Report on RTK vs. standalone GPS performance
  - Revised December 2026: the standalone-GPS errors in Table 1, the error values in the Conclusion and the Section 3 statements that relied on them were corrected to match the analysis scripts, Figure 6 was replaced with the corrected plot, and the date was corrected to 2025; the original submission is in the repository history.

- **Lab 3: IMU VectorNav VN100**
  - Inertial Measurement Unit (IMU) sensor integration
  - Orientation and angular velocity measurements
  - Stationary noise analysis
  - Allan deviation of the gyro axes (script and figure; the multi-hour input bag is not included)
  - **[Lab Report (PDF)](Lab%203%20IMU%20VectorNav%20VN100/Lab%203%20Report.pdf)** - Quiz documentation with IMU data analysis and video synchronization
  - The driver converted the gyro from deg/s to rad/s, but the VN-100 already reports rad/s. This was fixed after submission and the committed gyro figures were regenerated, so they differ from the PDF.
  - Revised December 2026: in Question 5 of the PDF, the Y-axis K was corrected to match the Allan deviation figure and the description of how N, B and K were obtained was corrected to match `allan_from_csv.py`, and the date was corrected to 2025; the original submission is in the repository history.

- **Lab 4: IMU Odometry**
  - Dead reckoning using IMU data
  - Trajectory reconstruction from inertial measurements
  - Magnetometer calibration (hard-iron and soft-iron correction)
  - Gyroscope and accelerometer integration
  - **[Lab Report (PDF)](Lab%204%20IMU%20Odometry/Lab%204%20Report.pdf)** - Circle and square walking analysis
  - The magnetometer heading was computed with the opposite sign to the gyro heading. This was fixed after submission and the heading and trajectory figures were regenerated; the PDF shows the originals.
  - Revised December 2026: the report date was corrected to 2025; the original submission is in the repository history.

- **Lab 5: Automotive Dead Reckoning**
  - Integration of VectorNav VN-100 IMU and BU-353N GPS for vehicle navigation
  - Heading and forward-velocity estimates fusing gyro, magnetometer, accelerometer and GPS data
  - Dead reckoning implementation for automotive applications
  - Complementary filtering and sensor fusion techniques
  - **[Lab Report (PDF)](Lab%205%20Automotive%20Dead%20Reckoning/Lab5%20Report.pdf)** - Automotive sensor fusion analysis
  - The heading code was corrected after submission (magnetometer yaw sign, trajectory alignment) and the committed figures were regenerated; the PDF report shows the figures as originally submitted. The rewritten pipeline is in [Automotive-Dead-Reckoning](https://github.com/Kiran1510/Automotive-Dead-Reckoning).

## Technologies Used

- **ROS2** - Robot Operating System for sensor data processing
- **Python** - Data analysis and visualization
- **GNSS/GPS** - Global positioning systems
- **IMU Sensors** - Inertial measurement units for orientation tracking

## Key Concepts

- Sensor fusion and integration
- Position and orientation estimation
- Error analysis and calibration
- Real-time data processing
- ROS2 driver development
- Statistical analysis and error characterization
- Dead reckoning and odometry

## Documentation

Each lab folder contains:
- **Reports (PDF)** - Analysis and results (Labs 1-5)
- **Source Code** - Python scripts for data collection and analysis
- **Data Visualization** - Plots and figures illustrating sensor performance
- **Analysis Scripts** - Tools for processing ROS2 bag files and sensor data

## Getting Started

### Prerequisites

- ROS2 (Jazzy), for the drivers only
- Python 3.x
- Python packages for the analysis scripts: numpy, pandas, scipy, matplotlib, utm, mcap-ros2-support (reads the Lab 1 and 2 bags), rosbags (Lab 5 `quaternion_data.py`)

### Running the Code

The analysis scripts find their data relative to their own folder and save figures next to themselves, so they can be run from anywhere in a fresh clone:

```bash
pip install numpy pandas scipy matplotlib utm mcap-ros2-support rosbags
python3 "Lab 2 RTK GPS/analysis/run_all_rtk_analyses.py"
python3 "Lab 4 IMU Odometry/5m_circle/plot_NE_from_heading.py"
```

- The Lab 1 scripts take bag folders as arguments and open the plot in a window instead of saving it, e.g. `python3 "Lab 1 GPS BU-353N/analysis/analyse_position_hist.py" --open "Lab 1 GPS BU-353N/data/open_data" --occluded "Lab 1 GPS BU-353N/data/occluded_stationary_data"`.
- Two scripts need data that is not in the repository: `Lab 3 .../imu_bag_1/allan_from_csv.py` (the multi-hour stationary bag) and `Lab 5 .../quaternion_data.py` (`driving_data_0.mcap`; its output, `imu_heading_data.csv`, is committed).

Each lab's `src/` folder is its own colcon workspace (Labs 1 and 2 both define a package called `gps_driver`, so build them separately):

```bash
cd "Lab 3 IMU VectorNav VN100"
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch vn_driver driver.launch.py port:=/dev/ttyUSB0
```

The Lab 1 and Lab 2 drivers start the same way with `ros2 launch gps_driver gps_launch.py` and `ros2 launch gps_driver rtk_driver_launch.py`.

## Analysis & Results

Each lab includes:
- A report in PDF format
- Recorded sensor data (the Lab 2 RTK data came from the course's receiver emulator)
- Analysis scripts for processing ROS2 bag files
- Plots and visualizations of sensor performance
- Performance metrics and error analysis
- Detailed observations and conclusions
- Comparisons with theoretical expectations

## Highlights

- **GPS Analysis**: RMS error about the mean position (stationary) and from a straight-line fit (walking)
- **RTK GPS**: 0.26 m RMS spread in open sky vs. 2.18 m occluded (emulated receiver)
- **IMU Calibration**: Hard-iron and soft-iron magnetometer correction
- **Dead Reckoning**: Integration-based position estimation with drift analysis
- **Sensor Fusion**: Complementary filtering of IMU, magnetometer and GPS data

## Author

**Kiran Sairam Bethi Balagangadaran**  
MS Robotics, Northeastern University

## License

This project is licensed under the MIT License - see the LICENSE file for details.

## Acknowledgments

- Dr Kris Dorsey
- Northeastern University EECE5554 Course Staff
- ROS2 Community
- Open-source sensor driver contributors
