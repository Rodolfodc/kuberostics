# Built locally from the repository root, never on GitHub Actions:
#   docker build -f deploy/cloud/trap_generator/Dockerfile -t vacuum-cloud-trap-generator:local .   then   k3d image import
FROM python:3.12-slim
RUN useradd --uid 10001 --no-create-home --shell /usr/sbin/nologin app
WORKDIR /app
COPY deploy/cloud/ingestion/requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY deploy/cloud/trap_generator/traps_core.py deploy/cloud/trap_generator/split.py deploy/cloud/trap_generator/traps.py ./
COPY specs/000-system/contracts/schemas/trap.v1.schema.json /app/schemas/
USER 10001
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
ENTRYPOINT ["python3", "/app/traps.py"]
