An attempt I'm giving at controlling force feedback for racing sim wheels in BeamNG.drive. Main goal is to add capability to lower force with user input like in a real car with power steering. This would mean the wheel still snaps into place and can even use high torque, but will still be easy for the driver to turn the wheel. 

pros - easier turning at low speeds, more realistic steering, better street driving experience

cons - less road feel, dull feeling wheel for racing

Potential improvements:
- add road texture by using jitter and varying square and sine waves with different frequencies and amplitude depending on the surface and speed. This allows potential for "feeling grip" without unrealistic pressure from wheel motor. 

Research torsion bar in power steering - By measuring torsion bar deflection, the system identifies when a user is turning and lightens the steering weight. When the driver lets go, the system instantly reverts to high-torque feedback driven by the vehicle's actual geometry.