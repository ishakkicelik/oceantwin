# When something does not work

Most messages of the program say what is wrong. Read the last line first.

## Messages {#sec:messages}

@@table messages small
Messages and what to do.

| You see | Do this |
|:--|:--|
| `oceantwin` is not recognized | write `python -m oceantwin_core` instead, or add the folder `Scripts` of Python to PATH |
| `externally-managed-environment` | Ubuntu: make an environment first, see {sec:ubuntu} |
| `no scenario file ...` | the terminal is in another folder than your file. Go there with `cd`, or check the spelling. The message lists the ready scenarios |
| `unknown entries ['from'] in the wind. Allowed: ...` | a name is spelled wrong. The right names stand behind *Allowed* |
| `the entry 'tp' is missing in the waves` | add this entry |
| `'speed' in the wind must be a number` | write `8` and not `8 m/s` |
| `... is no correct YAML text: ... line 3` | look at line 3: a tab instead of spaces, a missing bracket, or a line that begins in the wrong column |
| `the scenario needs a duration in s` | add a line such as `duration: 120` |
| `Package 'oceantwin_ros' not found` | ROS 2: type `source install/setup.bash` in this terminal |
| This viewer needs WebGL 2 | turn on hardware acceleration in the settings of the browser |
@@

## It runs, but ... {#sec:runs-but}

@@table strange small
Things that look wrong.

| What happens | Why, and what helps |
|:--|:--|
| It takes very long | Coast, walls and many vehicles cost time. Try `--duration 30` first. `coast_effects: false` below `ocean` is faster, but then no wall stops the waves. Use `dt: 0.04` for groups |
| `warning: boat touched ground` or the name of a structure | The vehicle hit something and was stopped there. Open the file with `oceantwin edit` and move the route |
| Two runs give the same numbers | The `seed` is the same. That is on purpose |
| The boat drives past the points | A boat needs room to turn. Put the points farther apart or give a lower `speed` |
| The boat holds its place after one ROS command | Send `cmd_vel` several times per second, see {sec:drive} |
| `finish_time_s` is `None` | The vehicle was not at the end of its route when the time was over. Give a longer `duration` |
| Gazebo stays empty for a while | The first start computes the waves near the coast, the sky and the ground. The next start is faster |
| ArduPilot does nothing | Both programs must run. Each one waits for the other |
@@

## Where to read on {#sec:read-on}

@@table read-on small first
Where the book `OceanTwin_Book.pdf` answers your question.

| Question | Chapters |
|:--|:--|
| How are the waves computed? | {n:waves}, {n:coast} |
| What moves the boat? | {n:motion}, {n:seakeeping} |
| How good are the numbers? What was tested, and against what? | {n:checks} |
| How do I add my own vehicle? | {n:ownvehicle} |
| How do ships keep clear of each other? | {n:swarms} |
| How does a ship break ice, and what does ice from spray do? | {n:ice} |
| How are platforms and their lines computed? | {n:offshore} |
| What can the program not do? | {n:limits} |
@@

Did you find a fault? Open an issue on the page of the project. Add your scenario file and the complete message. With the same file and the same `seed` we get the same run as you.
