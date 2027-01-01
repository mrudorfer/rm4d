# RM4D (ICRA 2025), CPU only, headless. Build from the root of the repository:
#
#   docker build -t rm4d:demo -f docker/Dockerfile .
#   docker run --init --rm --cpus=3 --memory=12g rm4d:demo          # demo, a few minutes
#
# Longer runs write to a mounted folder, see docker/REPLICATION_LOG.md:
#   mkdir -p out
#   docker run --init --rm -u "$(id -u):$(id -g)" -v "$PWD/out:/out" rm4d:demo \
#     python docker/replicate.py maps --robot franka --until 10000000 --out /out
FROM python:3.10.16-slim-bookworm

ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 MPLBACKEND=Agg MPLCONFIGDIR=/tmp \
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

RUN pip install --no-cache-dir \
    numpy==1.26.4 scipy==1.14.1 matplotlib==3.9.4 tqdm==4.67.1 pybullet==3.2.7

WORKDIR /opt/rm4d
COPY setup.py README.md LICENSE ./
COPY rm4d ./rm4d
RUN pip install --no-cache-dir --no-deps .
COPY experiment_scripts ./experiment_scripts
COPY docker ./docker

# the experiment scripts write to experiment_scripts/data
RUN useradd --create-home demo && mkdir experiment_scripts/data && chown demo experiment_scripts/data
USER demo
CMD ["python", "docker/demo.py"]
