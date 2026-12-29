# Contributing

Bug reports, new vehicles, sensors and scenes are welcome.

- **A bug.** Send the scenario file, the command and what you expected. A scenario of a few lines that shows the problem helps most.
- **A formula or a number.** Name the source in the code and in `THIRD_PARTY.md`, and add a test that compares the result with the source: a printed value, an exact solution or a measurement. A number without a source is allowed, but then the comment must say that it is assumed.
- **A vehicle.** One YAML file in `oceantwin_core/oceantwin_core/config/` is enough. Say at its top where the coefficients come from.
- **Code.** Plain Python with NumPy in the core. The core must run without ROS.
- **License.** What you send in gets the license of the part that it belongs to: MIT for the program, CC BY 4.0 for the book. Send only work that you may give under it, and name the source and license of everything that comes from others.

The tests:

```
pip install -e "oceantwin_core[test]"
python -m pytest oceantwin_core/test      # about 20 minutes on one processor, with pytest-xdist and -n auto much faster
```

With ROS 2, after `colcon build`:

```
python3 -m pytest oceantwin_ros/test
bash tools/check_gazebo.sh fleet
```

`python tools/check_links.py` finds broken links in these pages. `python tools/verify.py` runs all tests and writes `VERIFICATION.md`. Please run both before a release.

For a release, `python tools/make_release.py` writes the installer file into `dist/` and tests it, and `python tools/make_demo.py` makes the pages in `docs/` again.
