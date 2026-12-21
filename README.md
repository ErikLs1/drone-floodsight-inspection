# Drone FloodSight Inspection

After a flood, rescue teams need to know quickly where the water is, which houses it has reached and who needs
help. FloodSight simulates drones that fly over a flooded neighbourhood, photograph and scan it, and turn what
they see into a flood map that helps people decide where to go first.

**Status:** in progress.

## Start the app

PX4 flies the drone in Docker, and the app runs next to it in the same container. Run each command in its own terminal,
from the project folder.

**Terminal 1:** start the container and the bridge between PX4 and ROS 2. `NAV_DLL_ACT=0` lets PX4 fly without a
ground control station, and port 8000 is for the app.

```bash
docker run -it --rm --name px4-gazebo-ros2 -e PX4_PARAM_NAV_DLL_ACT=0 -p 127.0.0.1:8000:8000 -v "$PWD:/workspace" px4io/px4-sitl-gazebo-ros2:latest MicroXRCEAgent udp4 -p 8888
```

**Terminal 2:** start PX4 and Gazebo, without Gazebo's window.

```bash
docker exec -it px4-gazebo-ros2 /usr/local/bin/ros2-entrypoint.sh env HEADLESS=1 px4-gazebo
```

**Terminal 3:** start the app.

```bash
docker exec -it px4-gazebo-ros2 /usr/local/bin/ros2-entrypoint.sh python3 -m app.server
```

Open <http://localhost:8000>, drag a rectangle on the map, choose a height and press **Fly**. The 3D view needs the
internet, because the browser loads the library three.js from there.

## References

[1] B. Douglas, *Drone Simulation and Control*. MathWorks, 2018. Accessed: Dec. 20, 2026. [Online Video]. Available:
<https://www.mathworks.com/videos/series/drone-simulation-and-control.html>

[2] Y. Pei, S. Biswas, D. S. Fussell, and K. Pingali, "An elementary introduction to Kalman filtering," 2019,
*arXiv:1710.04055*. Accessed: Dec. 20, 2026. [Online]. Available: <https://arxiv.org/abs/1710.04055>

[3] V. D. Tang, T. J. Stokkermans, and A. Y. Zhang, "Focal length," in *StatPearls*. Treasure Island, FL, USA:
StatPearls Publishing, 2023. Accessed: Dec. 20, 2026. [Online]. Available:
<https://www.ncbi.nlm.nih.gov/books/NBK597385/>
