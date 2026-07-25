# Contributing to CV Gesture-Controlled Robotic Arm

Thank you for your interest in contributing to the **CV Gesture-Controlled Robotic Arm** project! We welcome contributions from developers, roboticists, and researchers.

---

## 📜 Code of Conduct

By participating in this project, you agree to maintain a respectful, welcoming, and inclusive environment for all community members.

---

## 🚀 How to Contribute

### 1. Reporting Bugs
Before creating a bug report, check open issues to ensure it hasn't been reported. When creating a bug report, please include:
- A clear, descriptive title.
- Steps to reproduce the issue.
- Expected vs. actual behavior.
- System details (Ubuntu version, ROS 2 distro, OpenCV/MediaPipe versions).
- Relevant terminal logs or `rqt_graph` screenshots.

### 2. Suggesting Features
Enhancement suggestions are tracked as GitHub issues. Provide:
- A concise summary of the proposed feature.
- Use case and motivation (e.g., hardware support, new gesture mode).
- Proposed implementation approach if applicable.

---

## 🔀 Git Workflow & Branching Strategy

We follow a feature-branch workflow.

1. **Fork the Repository**: Create your personal fork on GitHub.
2. **Clone your Fork**:
   ```bash
   git clone https://github.com/YOUR_USERNAME/cv-gesture-controlled-robotic-arm.git
   cd cv-gesture-controlled-robotic-arm
   ```
3. **Create a Feature Branch**:
   Use descriptive branch names with appropriate prefixes:
   - `feature/realsense-depth-driver`
   - `bugfix/joint-limit-clamping`
   - `docs/kinematics-diagram-update`

   ```bash
   git checkout -b feature/your-feature-name
   ```

---

## 📝 Commit Message Format

We enforce the **Conventional Commits** specification. Please format commit messages as follows:

```
<type>(<scope>): <short description>

[optional body]

[optional footer(s)]
```

### Commit Types:
- `feat`: A new feature (e.g., `feat(gesture): add fist closed emergency stop gesture`)
- `fix`: A bug fix (e.g., `fix(ik): correct shoulder offset computation`)
- `docs`: Documentation changes only (e.g., `docs(readme): add ROS 2 topic table`)
- `style`: Changes that do not affect code logic (whitespace, formatting)
- `refactor`: Code change that neither fixes a bug nor adds a feature
- `test`: Adding missing tests or updating existing tests
- `chore`: Build system or tool configuration updates

---

## 💻 Coding Standards & Linting

Before submitting a Pull Request, ensure your changes pass all linters and build tests:

### Python (`gesture_control`)
```bash
black workspace/src/gesture_control/
flake8 workspace/src/gesture_control/
```

### C++ (`robot_control`)
```bash
clang-format -i workspace/src/robot_control/src/*.cpp
```

### Build & Unit Verification
```bash
cd workspace/
colcon build --symlink-install
colcon test
```

---

## 📥 Submitting a Pull Request (PR)

1. Rebase your branch onto `main` to avoid merge conflicts:
   ```bash
   git fetch origin
   git rebase origin/main
   ```
2. Push your feature branch to your fork:
   ```bash
   git push origin feature/your-feature-name
   ```
3. Open a Pull Request on GitHub against `main`.
4. Ensure your PR description includes:
   - Summary of changes made.
   - Reference to associated issues (e.g., `Fixes #42`).
   - Screenshots/videos demonstratingGazebo or vision tracking results if UI/kinematics changed.
