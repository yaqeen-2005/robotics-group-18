#!/bin/bash
set -exo pipefail
source ~/miniforge3/etc/profile.d/conda.sh
conda activate gsnet
export CUDA_HOME=$CONDA_PREFIX
export TORCH_CUDA_ARCH_LIST="12.0"
export MAX_JOBS=${MAX_JOBS:-4}
WS=$(cd "$(dirname "$0")/.." && pwd)
TP=$WS/third_party

# --- sources + patches (idempotent) ---
# third_party/graspness = graspness(copy).rar from the course, extracted
test -f $TP/graspness/models/graspnet.py || { echo "extract graspness into $TP/graspness first"; exit 1; }
if ! grep -q c10::cuda::CUDACachingAllocator $TP/graspness/knn/src/knn.h; then
  (cd $TP/graspness && patch -p1 < $WS/patches/graspness-torch2.patch)
fi
if [ ! -d $TP/MinkowskiEngine ]; then
  git clone https://github.com/NVIDIA/MinkowskiEngine.git $TP/MinkowskiEngine
  git -C $TP/MinkowskiEngine checkout $(cat $WS/patches/MinkowskiEngine.commit)
fi
if ! grep -q "NVTX profiling ranges disabled" $TP/MinkowskiEngine/src/3rdparty/concurrent_unordered_map.cuh; then
  git -C $TP/MinkowskiEngine apply $WS/patches/MinkowskiEngine-cuda12.8-sm120.patch
fi

pip install "numpy<2" scipy tqdm Pillow "open3d==0.19.0" setuptools wheel

# --- MinkowskiEngine (patched for CUDA 12.8 / sm_120) ---
cd $TP/MinkowskiEngine
python setup.py install --force_cuda --blas=openblas \
    --blas_include_dirs=$CONDA_PREFIX/include --blas_library_dirs=$CONDA_PREFIX/lib
cd ~ && python -c "import MinkowskiEngine as ME; print('ME_OK', ME.__version__, ME.is_cuda_available())"

# --- pointnet2 / knn ---
cd $TP/graspness/pointnet2 && rm -rf build dist *.egg-info && python setup.py install
cd $TP/graspness/knn && rm -rf build dist *.egg-info && python setup.py install
cd ~ && python -c "import torch, pointnet2._ext; print('PN2_OK')"
cd ~ && python -c "import torch; from knn_pytorch import knn_pytorch; print('KNN_OK')"

# --- graspnetAPI (skip its pinned/heavy install_requires) ---
pip install transforms3d trimesh opencv-python-headless scikit-image scikit-learn \
    autolab_core cvxopt dill h5py grasp_nms
pip install --no-deps -e $TP/graspness/graspnetAPI
cd ~ && python -c "from graspnetAPI.graspnet_eval import GraspGroup; print('GNAPI_OK')"
echo BUILD_DONE
