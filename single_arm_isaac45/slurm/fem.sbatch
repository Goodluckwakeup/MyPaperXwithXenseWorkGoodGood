#!/usr/bin/env bash
#SBATCH --job-name=piper_fem
#SBATCH --nodes=1
#SBATCH --ntasks=1
#SBATCH --cpus-per-task=16
#SBATCH --mem=64G
#SBATCH --time=24:00:00
#SBATCH --output=logs/fem_%j.log
set -euo pipefail
: "${PROJECT_ROOT:?Set PROJECT_ROOT}"
: "${OUTPUT_ROOT:?Set OUTPUT_ROOT}"
: "${ISAAC_ROOT:?Set ISAAC_ROOT}"
: "${XENSE_ROOT:?Set XENSE_ROOT}"
: "${TACTILE_PYTHON:?Set TACTILE_PYTHON}"
cd "$PROJECT_ROOT"
srun --ntasks=1 python3 -u scripts/batch.py fem --workers 4 --output "$OUTPUT_ROOT"
