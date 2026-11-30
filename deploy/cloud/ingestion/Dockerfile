# Built locally from the repository root, never on GitHub Actions:
#   docker build -f deploy/cloud/ingestion/Dockerfile -t vacuum-cloud-ingestion:local .   then   k3d image import -c kuberostics ...
FROM python:3.12-slim
RUN useradd --uid 10001 --no-create-home --shell /usr/sbin/nologin app
WORKDIR /app
COPY deploy/cloud/ingestion/requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY deploy/cloud/ingestion/ingest_core.py deploy/cloud/ingestion/ingest.py ./
COPY specs/000-system/contracts/schemas/stuck_event.v1.schema.json /app/schemas/
USER 10001
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
ENTRYPOINT ["python3", "/app/ingest.py"]
