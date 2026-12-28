# XD-BOX

XD-BOX is an ongoing robotics engineering project bringing mechanical integration and PiPER arm control into one portfolio. The current package contains a CAD assembly candidate and a Windows/WSL control application with simulation, CAN diagnostics, and offline tests.

Author and portfolio owner — Mohamed Mobarak Ouaadou.

![CAD concept showing an arm above a quadruped platform](media/cad-concept.png)

*CAD concept from the development workspace. The image represents a design iteration. Its correspondence to the included CAD revision and a physical assembly remains to be confirmed.*

## Current work

| Area | Available material | Verification |
| --- | --- | --- |
| Arm software | Wired PS4 input, dashboard, joint controls, kinematic simulation, CAN feedback, startup checks, existing tests | 59 offline tests passed during packaging |
| Mechanical design | Fusion archive candidate and inventory of local CAD revisions | Candidate revision needs design review |
| Electronics | Component and interface inventory | Wiring, ratings, protection, and PCB design remain undocumented |
| Embedded firmware | Integration boundary documented | Custom firmware source has not been identified |
| Complete robot | CAD concept | Full system integration and physical motion remain unverified |

## Explore the project

- [Software setup and operation](software/piper-control/README.md)
- [System architecture](docs/architecture.md)
- [Verification record](docs/testing.md)
- [Mechanical assets and revision status](mechanical/README.md)
- [Electronics inventory](electronics/README.md)
- [Firmware scope](firmware/README.md)
- [Preparation for publication](docs/publication.md)
- [Upstream references and rights review](THIRD_PARTY_NOTICES.md)

## Run the offline tests

The packaged control application uses Windows with Python 3.14 and Ubuntu-22.04 under WSL. Offline tests run in Ubuntu with Python 3.10 and NumPy 2.2.6. From PowerShell in the repository root, run

```powershell
wsl.exe -d Ubuntu-22.04 --cd "$PWD/software/piper-control" -- env OPENBLAS_NUM_THREADS=1 python3 -B -m unittest discover -v
```

For the interactive simulator, follow the software README, install its dependencies with `Install.cmd`, connect the supported wired PS4 controller to Windows, and open `1-Simulator.cmd`. The controller-free offline tests are the quickest entry point.

Physical operation requires the commissioning procedure in the software README. Recorded collision-protection and gripper checks prevent live operation in the documented bench condition. Physical motion, stopping distance, and full-range performance still require verification.

## Engineering scope

This portfolio presents application control, simulation, diagnostics, and mechanical integration work. AgileX supplies the arm platform and protocol references. Vendor geometry and any third-party CAD components need their original attribution and applicable permissions carried into publication.

The next work is to select the mechanical baseline, recover wiring and power documentation, record a simulator demonstration, and verify the complete assembly. See the publication checklist for the concrete files still needed.
