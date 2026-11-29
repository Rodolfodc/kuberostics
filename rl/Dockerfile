# Training and test image of the learned escape policy (spec 008). Code and configs are mounted at run time by
# rl/run.sh, so the image holds only the pinned Python packages.
FROM python:3.12-slim
ENV PIP_NO_CACHE_DIR=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
COPY requirements.txt /tmp/requirements.txt
RUN pip install -r /tmp/requirements.txt
WORKDIR /work
