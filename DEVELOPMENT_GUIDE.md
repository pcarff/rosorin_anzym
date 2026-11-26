# GCS & Robot Workspace Quick-Start Guide

Follow these simple steps to manage your development environment, synchronize code to the vehicle, and keep your AI coding assistants aligned.

---

## 🛠️ One-Time First Setup

Run this command the very first time you set up your workstation to automatically generate SSH keys, build your `~/.ssh/config` profiles, and register your public key directly with the robot:

```bash
chmod +x manage_workspace.sh
./manage_workspace.sh init
```
*Note: You may be asked to type your robot's password one final time during this step.*

---

## 🚀 Daily Session Start Routine

Every time you sit down at your workstation to begin a new coding block, open a terminal in your project root and run:

```bash
./manage_workspace.sh start
```

### What this does:
1. **Pings the vehicle** to ensure it is powered on and accessible over your local network.
2. **Validates your cryptographic keys** to ensure passwordless terminal access works seamlessly.
3. **Prints an onboarding prompt** to feed directly into your AI coding windows.

---

## 🤖 Directing Your AI Assistant

When starting a chat session with an AI code generator, paste this exact text in your very first message:

> *"Please read `.github/AI_WORKSPACE_CONTEXT.md` before writing or modifying any code. You must strictly adhere to the target workspace boundaries and development rules defined inside it."*

---

## 📦 Deploying Code to the Vehicle

Whenever you finish a feature, fix a bug, or accept code written by the AI inside the `/src/robot_nodes/` or `/src/interfaces/` folders, synchronize and build the target code instantly by running:

```bash
./manage_workspace.sh deploy
```

### What this does:
1. **Filters your workspace** to copy *only* the designated robot and shared message folders.
2. **Blocks native GCS code** (`/src/gcs_ui/`), local `.vscode` folders, and build caches from polluting the vehicle.
3. **Triggers a remote build loop** on the robot via SSH (`colcon build --symlink-install`) so the code is compiled and ready to run immediately.
