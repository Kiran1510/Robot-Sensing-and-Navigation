# Robot Sensing and Navigation

Some of the work I did for the **EECE5554 - Robot Sensing and Navigation** course at Northeastern University.

## Course Overview

This repository contains my approach to projects involving, among several other things, writing Python drivers in ROS2 for various sensors and navigation systems used in robotics, including GPS, RTK GPS, IMU sensors, and ROS2 implementations. Each lab includes comprehensive technical reports documenting methodologies, analysis, and results.

## Repository Structure

### Lab Assignments

- **Lab 0: ROS/Linux/Git Basics**
  - Introduction to ROS2, Linux environment, and version control with Git

- **Lab 1: GPS BU-353N**
  - GPS data collection and analysis using the BU-353N sensor
  - Position accuracy evaluation and error characterization
  - Statistical analysis of stationary and moving data
  - **[Lab Report (PDF)](Lab%201%20GPS%20BU-353N/Lab%201%20Report.pdf)** - Detailed quiz responses with error analysis and visualization

- **Lab 2: RTK GPS**
  - Real-Time Kinematic (RTK) GPS positioning
  - High-precision positioning with centimeter-level accuracy
  - Analysis of stationary and moving RTK data
  - Comparison between standard GPS and RTK performance
  - **[Lab Report (PDF)](Lab%202%20RTK%20GPS/Lab%202%20Report.pdf)** - Comprehensive report on RTK vs. standalone GPS performance

- **Lab 3: IMU VectorNav VN100**
  - Inertial Measurement Unit (IMU) sensor integration
  - Orientation and angular velocity measurements
  - Sensor calibration and error analysis
  - Allan Deviation analysis for sensor characterization
  - **[Lab Report (PDF)](Lab%203%20IMU%20VectorNav%20VN100/Lab%203%20Report.pdf)** - Quiz documentation with IMU data analysis and video synchronization

- **Lab 4: IMU Odometry**
  - Dead reckoning using IMU data
  - Trajectory reconstruction from inertial measurements
  - Magnetometer calibration (hard-iron and soft-iron correction)
  - Gyroscope and accelerometer integration
  - **[Lab Report (PDF)](Lab%204%20IMU%20Odometry/Lab%204%20Report.pdf)** - Complete analysis of circle and square walking patterns

- **Lab 5: Automotive Dead Reckoning**
  - Integration of VectorNav VN-100 IMU and BU-353N GPS for vehicle navigation
  - Multi-sensor fusion for improved positioning accuracy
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
- **Technical Reports (PDF)** - Comprehensive reports with analysis and results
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
- Comprehensive technical reports in PDF format
- Data collected and analyzed from actual sensor experiments
- Analysis scripts for processing ROS2 bag files
- Plots and visualizations of sensor performance
- Performance metrics and error analysis
- Detailed observations and conclusions
- Comparisons with theoretical expectations

## Highlights

- **GPS Analysis**: Statistical error characterization with RMS calculations and HDOP analysis
- **RTK GPS**: Demonstrated centimeter-level accuracy in open environments
- **IMU Calibration**: Hard-iron and soft-iron magnetometer correction
- **Dead Reckoning**: Integration-based position estimation with drift analysis
- **Sensor Fusion**: Multi-sensor integration for improved navigation accuracy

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
