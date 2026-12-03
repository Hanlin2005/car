# Autonomous Car

After every change to the car app, run `./deploy.sh` without being asked, unless the user says not to.
It backs up the code on the car, copies the new code, restarts `user:car` and checks the page and gyro.

- Finish and check the whole change first. Do not deploy half-made edits.
- Never press Run or otherwise start a driving mode. The user does that, beside the car.
- If the car is running a mode, or deploying fails, say so instead of forcing it.
- Report any gyro warning: corners and obstacle passing do not work without the gyro.
