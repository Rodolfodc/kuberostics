# Image of the cloud training and twin Jobs (009b-R14, R15; deploy/k8s/{training,twin}-job.yaml.tpl). Unlike
# rl/Dockerfile it carries the code. Built locally from the repository root, never on GitHub Actions:
#   docker build -f rl/cloud.Dockerfile -t vacuum-cloud-rl:local .      then   k3d image import
FROM python:3.12-slim
ENV PIP_NO_CACHE_DIR=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
COPY rl/requirements.cloud.txt rl/requirements.lock.txt /tmp/
RUN pip install -r /tmp/requirements.cloud.txt -c /tmp/requirements.lock.txt
RUN useradd --uid 10001 --no-create-home --shell /usr/sbin/nologin app
COPY rl/envs /repo/rl/envs
COPY rl/escape_rl /repo/rl/escape_rl
COPY rl/scripts /repo/rl/scripts
COPY rl/configs /repo/rl/configs
COPY src/vacuum_coverage/vacuum_coverage /repo/src/vacuum_coverage/vacuum_coverage
ENV PYTHONPATH=/repo/rl:/repo/src/vacuum_coverage
WORKDIR /repo/rl
USER 10001
