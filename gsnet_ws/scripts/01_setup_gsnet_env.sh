#!/bin/bash
set -exo pipefail
cd ~
if [ ! -x ~/miniforge3/bin/conda ]; then
  curl -fsSL -o Miniforge3.sh https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh
  bash Miniforge3.sh -b -p ~/miniforge3
  rm Miniforge3.sh
fi
source ~/miniforge3/etc/profile.d/conda.sh
conda env list | grep -q '^gsnet ' || conda create -y -n gsnet python=3.10
conda activate gsnet
# nvcc + CUDA dev libs 12.8 (cuBLAS/cuSPARSE headers needed by MinkowskiEngine)
conda install -y -c nvidia/label/cuda-12.8.1 cuda-nvcc cuda-cudart-dev cuda-libraries-dev cuda-cccl cuda-nvrtc-dev
conda install -y -c conda-forge openblas ninja
pip install --index-url https://download.pytorch.org/whl/cu128 torch==2.7.1 torchvision==0.22.1
python -c "import torch;print('TORCH', torch.__version__, torch.version.cuda, torch.cuda.is_available(), torch.cuda.get_device_name(0), torch.cuda.get_arch_list())"
python -c "import torch;x=torch.randn(1000,1000,device='cuda');print('MATMUL_OK', (x@x).sum().item()!=0)"
echo SETUP_DONE
