# Built locally from the repository root, never on GitHub Actions:
#   docker build -f deploy/cloud/approval/Dockerfile -t vacuum-cloud-approval:local .   then   k3d image import
FROM python:3.12-slim
RUN useradd --uid 10001 --no-create-home --shell /usr/sbin/nologin app
WORKDIR /app
COPY deploy/cloud/ingestion/requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY deploy/cloud/approval/approval_core.py deploy/cloud/approval/pages.py deploy/cloud/approval/web.py deploy/cloud/approval/app.py ./
USER 10001
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
ENTRYPOINT ["python3", "/app/app.py"]
