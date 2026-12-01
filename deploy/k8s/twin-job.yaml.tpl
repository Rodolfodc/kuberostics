# Digital twin Job of the cloud cycle (009b-R15): 2D evaluation of a candidate on the held-out traps. Rendered one run at a
# time by scripts/render-job.sh, never by Terraform apply:
# a Job starts as soon as it exists. Submit (asks for confirmation):
#   scripts/render-job.sh twin <run_id> | tools/k3s.sh create -f -
# The entry point rl/scripts/twin_job.py and the image are the owner's: the image must carry the repository's rl/ and
# src/vacuum_coverage under /repo (rl/Dockerfile holds only the Python packages), be built locally and imported with k3d.
# RUN_ID names the candidate to evaluate; eval.json goes to policies/candidates/<RUN_ID>/ ; only /work and /tmp are writable.
apiVersion: batch/v1
kind: Job
metadata:
  name: ${job_name}
  namespace: ${namespace}
  labels: {app: twin}
spec:
  backoffLimit: 0
  activeDeadlineSeconds: ${deadline_seconds}
  template:
    metadata:
      labels: {app: twin}
    spec:
      restartPolicy: Never
      automountServiceAccountToken: false
      securityContext: {runAsNonRoot: true, runAsUser: 10001, runAsGroup: 10001, seccompProfile: {type: RuntimeDefault}}
      containers:
        - name: twin
          image: ${image}
          imagePullPolicy: Never
          command: ${jsonencode(command)}
          workingDir: /repo/rl
          env:
            - {name: RUN_ID, value: ${jsonencode(run_id)}}
            - {name: S3_ENDPOINT, value: "http://policy-store:9000"}
            - {name: PYTHONPATH, value: "/repo/rl:/repo/src/vacuum_coverage"}
            - {name: PYTHONDONTWRITEBYTECODE, value: "1"}
            - {name: HOME, value: /work}
            - {name: RL_RUNS_DIR, value: /work/runs}
            - {name: RL_GIT_SHA, value: ${jsonencode(git_sha)}}
            - {name: OMP_NUM_THREADS, value: "1"}
            - {name: MKL_NUM_THREADS, value: "1"}
            - name: S3_ACCESS_KEY
              valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-user}}
            - name: S3_SECRET_KEY
              valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-password}}
          resources:
            requests: {cpu: "1", memory: 1Gi}
            limits: {cpu: ${jsonencode(cpu_limit)}, memory: ${jsonencode(memory_limit)}}
          securityContext: {allowPrivilegeEscalation: false, readOnlyRootFilesystem: true, capabilities: {drop: [ALL]}}
          volumeMounts:
            - {name: work, mountPath: /work}
            - {name: tmp, mountPath: /tmp}
      volumes:
        - {name: work, emptyDir: {}}
        - {name: tmp, emptyDir: {}}
