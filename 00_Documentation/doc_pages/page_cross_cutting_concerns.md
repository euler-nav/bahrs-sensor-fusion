\page page_cross_cutting_concerns Cross-cutting concepts

@section p_ccc_sec_coordinate_frames Coordinate frames

@section p_ccc_sec_rotation_parameters Rotation parameters

@subsection p_ccc_subsec_euler_angles Euler angles

Conventional aerospace Euler angles represent a transformation from the base coordinate frame (NED)
to the target coordinate frame (sensor frame) by rotating around Z-axis, then around the Y-axis, and finally
around the X-axis. Hence the rotation matrix from the sensor coordinate frame to NED frame takes the form

@f{equation}{

\mathbf{R}_{ns} = \begin{pmatrix} \cos\psi & -\sin\psi & 0 \\
                                  \sin\psi & \cos\psi & 0 \\
                                  0 & 0 & 1 \end{pmatrix}
                  \begin{pmatrix} \cos\vartheta & 0 & \sin\vartheta \\
                                  0 & 1 & 0 \\
                                  -\sin\vartheta & 0 & \cos\vartheta \end{pmatrix}
                  \begin{pmatrix} 1 & 0 & 0 \\
                                  0 & \cos\varphi & -\sin\varphi \\
                                  0 & \sin\varphi & \cos\varphi \end{pmatrix} =
                  \begin{pmatrix} \cos\vartheta \cos\psi & \sin\varphi \sin\vartheta \cos\psi - \cos\varphi \sin\psi & \cos\varphi \sin\vartheta \cos\psi + \sin\varphi \sin\psi \\
                                  \cos\vartheta \sin\psi & \sin\varphi \sin\vartheta \sin\psi + \cos\varphi \cos\psi & \cos\varphi \sin\vartheta \sin\psi - \sin\varphi \cos\psi \\
                                  -\sin\vartheta & \sin\varphi \cos\vartheta & \cos\varphi \cos\vartheta \end{pmatrix}			  

@f}

@subsection p_ccc_subsubsec_euler_angles_312_to_dcm Euler angles 3-1-2 to rotation matrix

Similarly to the conventional aerospace Euler angles it is possible to introduce Euler angles that represent a transformation
from the base coordinate frame (NED) to the target coordinate frame (sensor frame) by rotating around Z-axis, then around X-axis,
and lastly around Y-axis. Let us call these angle parameters "Euler angles 3-1-2". Then

@f{equation}{

\mathbf{R}_{ns} = \begin{pmatrix} \cos\psi & -\sin\psi & 0 \\
                                  \sin\psi & \cos\psi & 0 \\
                                  0 & 0 & 1 \end{pmatrix}
                  \begin{pmatrix} 1 & 0 & 0 \\
                                  0 & \cos\varphi & -\sin\varphi \\
                                  0 & \sin\varphi & \cos\varphi \end{pmatrix}
                  \begin{pmatrix} \cos\vartheta & 0 & \sin\vartheta \\
                                  0 & 1 & 0 \\
                                  -\sin\vartheta & 0 & \cos\vartheta \end{pmatrix} =
                  \begin{pmatrix}  \cos\vartheta \cos\psi - \sin\varphi \sin\vartheta \sin\psi & -\cos\varphi \sin\psi & \sin\vartheta \cos\psi + \sin\varphi \cos\vartheta \sin\psi \\
                                   \cos\vartheta \sin\psi + \sin\varphi \sin\vartheta \cos\psi & \cos\varphi \cos\psi & \sin\vartheta \sin\psi - \sin\varphi \cos\vartheta \cos\psi \\
                                   -\cos\varphi \sin\vartheta & \sin\varphi & \cos\varphi \cos\vartheta \end{pmatrix}			  

@f}

@subsection p_ccc_subsubsec_euler_angles_to_euler_angles_312 Conversion of aerospace Euler angles to Euler angles 3-1-2

@f{eqnarray}{

\varphi^{312} & = \arcsin \left( \sin\varphi \cos\vartheta \right) \\
\vartheta^{312} & = atan2(\sin\vartheta, \cos\varphi \cos\vartheta) \\
\psi^{312} & = atan2(-\sin\varphi \sin\vartheta \cos\psi + \cos\varphi \sin\psi, \sin\varphi \sin\vartheta \sin\psi + \cos\varphi \cos\psi)

@f}

Herein the \f( atan2(Y, X) \f) is [the four-quadrant arctangent function](https://en.wikipedia.org/wiki/Atan2).
