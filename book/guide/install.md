# Install the program

You need a computer with Windows or Linux, Python 3.10 or newer, and a browser. ROS 2 and Gazebo are not needed for the first nine chapters.

## Windows {#sec:windows}

**1. Install Python.** Take it from python.org. When the installer asks whether Python shall be added to PATH, say yes.

**2. Get the program.** Open [github.com/ishakkicelik/oceantwin](https://github.com/ishakkicelik/oceantwin), press the green button *Code* and choose *Download ZIP*. Unpack the file, for example into your documents. The new folder has the name `oceantwin-main`.

**3. Open a terminal in this folder.** Right-click the folder `oceantwin-main` in the Explorer and choose *Open in Terminal*. The folder must contain another one with the name `oceantwin_core`.

**4. Install.**

```bash
pip install -e oceantwin_core
```

This also gets NumPy, PyYAML and Pillow, the three packages that the program needs. The last line must begin with `Successfully installed`.

**5. Check it.**

```bash
oceantwin list
```

You see the names of all vehicles and scenarios:

```console
vehicles
  artemis                    ARTEMIS 56, displacement motor yacht of 56 m ...
  bluerov2                   BlueROV2 with six T200 thrusters ...
  ...
scenarios
  auv_survey                 A REMUS 100 surveys an area at 15 m depth ...
  ...
```

The long form `python -m oceantwin_core` does the same as `oceantwin`. Use it when Windows does not find the short one.

## Ubuntu {#sec:ubuntu}

Ubuntu 24.04 does not let `pip` change the Python of the system. Make an environment of your own first:

```bash
sudo apt install python3-venv
python3 -m venv ~/ocean
source ~/ocean/bin/activate
pip install -e oceantwin_core
oceantwin list
```

In every new terminal you need the third line again. {sec:ros} shows the installation with ROS 2 and Gazebo. There the build makes the command `oceantwin`, and you do not need the environment.

@@note
The option `--plot` needs one more package. Get it with `pip install matplotlib`.
@@
