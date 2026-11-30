# Training and test image of the learned escape policy (spec 008). Code and configs are mounted at run time by
# rl/run.sh, so the image holds only the pinned Python packages.
FROM python:3.12-slim
ENV PIP_NO_CACHE_DIR=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
# X11 client libraries for the optional window (RL_GUI=1, rl/README.md "Watching the robot"); headless runs never load them.
RUN apt-get update && apt-get install -y --no-install-recommends libx11-6 libxext6 libxcursor1 libxrandr2 libxi6 \
        libxinerama1 libxfixes3 libxrender1 libxss1 \
    && rm -rf /var/lib/apt/lists/*
COPY requirements.txt /tmp/requirements.txt
RUN pip install -r /tmp/requirements.txt
WORKDIR /work
