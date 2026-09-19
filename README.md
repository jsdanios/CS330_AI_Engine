# CS330_AI_Engine
A framework for building and testing game AI algorithms



TODO:
1. Add a Player that can move around the window using WASD. A black circle is fine for now.
2. Add an NPC class that can have multiple instances. Different color circles are fine.
3. Allow NPC AI to be controlled by external files, i.e. make function calls from these files. These files will contain the algorithms written by the students.
    - To start, the NPC movement should be controlled this way


Future Ideas:
- Add obstacles/maze to the window that the player and NPCs must navigate around
- Add home screen, start and stop buttons



Python Install Instructions
1. go to https://www.python.org/downloads/ and download the Python install manager
2. run the install manager and follow the prompts, selecting "y" each time
    - note that it is important to update the PATH variable
3. after installation, confirm that it is successful by opening a terminal and running "python --version" (if you are on Windows)
    - note that this command should execute as along as the installation was successful
4. run "python -m pip install pygame"
    - if this fails, try running "python -m pip install pygame-ce"
