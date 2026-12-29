# CushionCatch (IROS 2025): headless replication of the simulation, CPU only.
#   docker build -t osrr/bingjiechen-thu__cushioncatch:demo .
#   docker run --rm --init --network none osrr/bingjiechen-thu__cushioncatch:demo
# Larger batch with raw data (N throws, 2 processes):
#   docker run --rm --init --network none -v "$PWD/out:/out" -e OUT_DIR=/out \
#     osrr/bingjiechen-thu__cushioncatch:demo python docker/batch.py --n 2000 --procs 2
FROM python:3.9-slim-bookworm

ENV PYTHONUNBUFFERED=1 MPLBACKEND=Agg OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
RUN apt-get update \
 && apt-get install -y --no-install-recommends build-essential git \
 && rm -rf /var/lib/apt/lists/*

# Versions of requirements.txt; the CUDA wheels and the packages that nothing imports are left out.
RUN pip install --no-cache-dir torch==2.4.1+cpu --extra-index-url https://download.pytorch.org/whl/cpu
RUN pip install --no-cache-dir \
      numpy==1.26.4 scipy==1.13.1 matplotlib==3.9.4 pandas==2.3.2 scikit-learn==1.6.1 \
      cvxpy==1.7.2 clarabel==0.11.1 osqp==1.0.4 scs==3.2.8 qpsolvers==4.8.1 \
      roboticstoolbox-python==1.1.1 rtb-data==1.0.1 spatialgeometry==1.1.0 \
      spatialmath-python==1.1.14 ansitable==0.11.4 pgraph-python==0.6.3 websockets==13.1
# README: "pip install -e ." of a Swift clone. Its present master needs Python >= 3.10 and spatialgeometry >= 1.4.2;
# 1.1.0 is the release that was current when the repository was published (September 2025).
RUN pip install --no-cache-dir swift-sim==1.1.0

RUN useradd -m -u 1001 demo
WORKDIR /opt/cc
COPY --chown=demo:demo robot_catch.py ./
COPY --chown=demo:demo Compliance_Learner ./Compliance_Learner
COPY --chown=demo:demo Env ./Env
COPY --chown=demo:demo POC ./POC
COPY --chown=demo:demo PRC ./PRC
COPY --chown=demo:demo Plot ./Plot
# Line 34 of robot_catch.py has stray text after the matrix ("]collision flags"): a SyntaxError.
RUN sed -i '34s/\]collision flags$/]/' robot_catch.py && python -m py_compile robot_catch.py
COPY --chown=demo:demo docker ./docker
RUN chown demo:demo /opt/cc
USER demo
CMD ["bash", "docker/run_demo.sh"]
