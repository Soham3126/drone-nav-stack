# Jazzy version of drone-nav-stack

`drone_nav_jazzy.bundle` holds two commits on top of the team's branch `ws-c/planner` (`4675cab`). Copy it to your home
folder on the Pi 5 (or on a laptop with Ubuntu 24.04), then:

```
mkdir -p ~/drone_ws
git clone https://github.com/Soham3126/drone-nav-stack.git ~/drone_ws/src
cd ~/drone_ws/src
git fetch ~/drone_nav_jazzy.bundle jazzy:jazzy
git checkout jazzy
```

Then follow `setup/INSTALL_PI5.md` on the Pi, or `setup/INSTALL.md` on a laptop (skip their clone step). What changed
and what was re-tested: `JAZZY_NOTES.md`.

To put it on GitHub, someone with write access runs `git push origin jazzy`. The Humble branches are not touched.
