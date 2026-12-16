#!/usr/bin/env bash
#SBATCH --job-name=piper_capture
#SBATCH --array=0-3%4
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --gres=gpu:1
#SBATCH --cpus-per-task=8
#SBATCH --mem=32G
#SBATCH --time=12:00:00
#SBATCH --output=logs/capture_%A_%a.log
set -euo pipefail
: "${PROJECT_ROOT:?Set PROJECT_ROOT to single_arm_isaac45 absolute path}"
: "${ISAAC_ROOT:?Set ISAAC_ROOT}"
: "${OUTPUT_ROOT:?Set OUTPUT_ROOT to shared data storage}"
cd "$PROJECT_ROOT"
# Inherit the scheduler's device visibility without fabricating Slurm variables.
srun --ntasks=1 python3 -u scripts/slurm_capture.py
