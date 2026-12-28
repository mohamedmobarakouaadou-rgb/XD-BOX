# Upstream references and rights review

The control application's README cites AgileX PiPER-X geometry, joint profiles, protocol definitions, and firmware references. Its kinematic model is informed by vendor geometry. Preserve those references and establish the applicable licenses for reused material before public distribution.

- [AgileX arm geometry](https://github.com/agilexrobotics/agx_arm_urdf)
- [AgileX Python arm library](https://github.com/agilexrobotics/pyAgxArm)
- [AgileX PiPER SDK](https://github.com/agilexrobotics/piper_sdk)

The CAD concept includes a quadruped and arm. The ownership and redistribution terms for imported components remain to be traced. The selected Fusion archive may embed those components. Review its dependency and component origins before publishing it.

The runtime uses Python, NumPy, hidapi, Windows, WSL, and Linux SocketCAN. Dependencies are installed separately. Review their applicable terms when distributing bundled builds.

A project-wide license has not been selected. The portfolio owner's contributions and third-party materials need an appropriate licensing decision once provenance is established.
