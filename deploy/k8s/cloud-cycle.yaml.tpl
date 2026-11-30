# Cloud cycle storage and wiring (spec 009b, R11, R12, R17, R18): DynamoDB Local, bucket init Job, ingestion, trap generator,
# NodePorts for the robot on the host network. Rendered with cloud-sync.yaml.tpl (Mosquitto, MinIO) when enable_cloud_sync = true.
# Credentials come from Secrets created out of band (infra/README.md); none is rendered or in git.
# Images ending in :local are built on this machine and imported with `k3d image import` (imagePullPolicy Never), never on CI.
apiVersion: v1
kind: PersistentVolumeClaim
metadata:
  name: dynamodb-data
  namespace: ${namespace}
spec:
  accessModes: [ReadWriteOnce]
  resources:
    requests:
      storage: ${dynamodb_volume_size}
---
apiVersion: apps/v1
kind: Deployment
metadata:
  name: dynamodb
  namespace: ${namespace}
  labels: {app: dynamodb}
spec:
  replicas: 1
  strategy: {type: Recreate}
  selector:
    matchLabels: {app: dynamodb}
  template:
    metadata:
      labels: {app: dynamodb}
    spec:
      automountServiceAccountToken: false
      securityContext: {runAsNonRoot: true, runAsUser: 1000, runAsGroup: 1000, fsGroup: 1000, seccompProfile: {type: RuntimeDefault}}
      containers:
        - name: dynamodb
          image: ${dynamodb_image}
          imagePullPolicy: IfNotPresent
          args: ["-jar", "DynamoDBLocal.jar", "-sharedDb", "-dbPath", "/data"]   # the image entrypoint is java
          ports: [{containerPort: 8000}]
          resources:
            requests: {cpu: 100m, memory: 256Mi}
            limits: {cpu: "1", memory: 1Gi}
          securityContext: {allowPrivilegeEscalation: false, readOnlyRootFilesystem: true, capabilities: {drop: [ALL]}}
          livenessProbe:
            tcpSocket: {port: 8000}
            initialDelaySeconds: 15
            periodSeconds: 15
          volumeMounts:
            - {name: data, mountPath: /data}
            - {name: tmp, mountPath: /tmp}   # exec-able: the SQLite native library is extracted and loaded from here
      volumes:
        - {name: data, persistentVolumeClaim: {claimName: dynamodb-data}}
        - {name: tmp, emptyDir: {}}
---
apiVersion: v1
kind: Service
metadata:
  name: dynamodb
  namespace: ${namespace}
spec:
  selector: {app: dynamodb}
  ports: [{name: http, port: 8000, targetPort: 8000}]
---
# NodePorts: a robot container on the host network reaches the broker and the weights store at <k3d node IP>:<port>.
apiVersion: v1
kind: Service
metadata:
  name: mosquitto-external
  namespace: ${namespace}
spec:
  type: NodePort
  selector: {app: mosquitto}
  ports: [{name: mqtt, port: 1883, targetPort: 1883, nodePort: ${mqtt_node_port}}]
---
apiVersion: v1
kind: Service
metadata:
  name: policy-store-external
  namespace: ${namespace}
spec:
  type: NodePort
  selector: {app: policy-store}
  ports: [{name: s3, port: 9000, targetPort: 9000, nodePort: ${s3_node_port}}]
---
apiVersion: v1
kind: ConfigMap
metadata:
  name: cloud-init
  namespace: ${namespace}
data:
  init-buckets.sh: |
    ${indent(4, init_script)}
  policies-anonymous.json: |
    ${indent(4, anonymous_policy)}
---
# Bucket init: stuck-raw, stuck-rejected, traps, policies (versioned); anonymous read of policies/approved/ only (009b-R17).
# A Job's pod template is immutable: after changing it, delete the Job (tools/k3s.sh delete job cloud-init) and apply again.
apiVersion: batch/v1
kind: Job
metadata:
  name: cloud-init
  namespace: ${namespace}
spec:
  backoffLimit: 3
  activeDeadlineSeconds: 600
  template:
    spec:
      restartPolicy: Never
      automountServiceAccountToken: false
      securityContext: {runAsNonRoot: true, runAsUser: 1001, seccompProfile: {type: RuntimeDefault}}
      containers:
        - name: init
          image: ${mc_image}
          imagePullPolicy: IfNotPresent
          command: ["sh", "/init/init-buckets.sh"]
          env:
            - {name: S3_ENDPOINT, value: "http://policy-store:9000"}
            - {name: MC_CONFIG_DIR, value: /tmp/mc}
            - {name: POLICY_FILE, value: /init/policies-anonymous.json}
            - name: MINIO_ROOT_USER
              valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-user}}
            - name: MINIO_ROOT_PASSWORD
              valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-password}}
          resources:
            requests: {cpu: 50m, memory: 64Mi}
            limits: {cpu: 500m, memory: 256Mi}
          securityContext: {allowPrivilegeEscalation: false, readOnlyRootFilesystem: true, capabilities: {drop: [ALL]}}
          volumeMounts:
            - {name: init, mountPath: /init, readOnly: true}
            - {name: tmp, mountPath: /tmp}
      volumes:
        - {name: init, configMap: {name: cloud-init}}
        - {name: tmp, emptyDir: {}}
---
apiVersion: apps/v1
kind: Deployment
metadata:
  name: ingestion
  namespace: ${namespace}
  labels: {app: ingestion}
spec:
  replicas: 1
  strategy: {type: Recreate}
  selector:
    matchLabels: {app: ingestion}
  template:
    metadata:
      labels: {app: ingestion}
    spec:
      automountServiceAccountToken: false
      securityContext: {runAsNonRoot: true, runAsUser: 10001, runAsGroup: 10001, seccompProfile: {type: RuntimeDefault}}
      containers:
        - name: ingestion
          image: ${ingestion_image}
          imagePullPolicy: ${image_pull_policy}
          env:
            - {name: MQTT_HOST, value: mosquitto}
            - {name: S3_ENDPOINT, value: "http://policy-store:9000"}
            - {name: DYNAMODB_ENDPOINT, value: "http://dynamodb:8000"}
            - {name: AWS_DEFAULT_REGION, value: us-east-1}
            - name: MQTT_USER
              valueFrom: {secretKeyRef: {name: ${ingestion_secret_name}, key: mqtt-user}}
            - name: MQTT_PASSWORD
              valueFrom: {secretKeyRef: {name: ${ingestion_secret_name}, key: mqtt-password}}
            - name: AWS_ACCESS_KEY_ID   # DynamoDB Local does not check them; any value, still taken from the Secret
              valueFrom: {secretKeyRef: {name: ${ingestion_secret_name}, key: aws-access-key-id}}
            - name: AWS_SECRET_ACCESS_KEY
              valueFrom: {secretKeyRef: {name: ${ingestion_secret_name}, key: aws-secret-access-key}}
            - name: S3_ACCESS_KEY   # MinIO root credentials of this local cluster; a scoped service account is future work
              valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-user}}
            - name: S3_SECRET_KEY
              valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-password}}
          resources:
            requests: {cpu: 50m, memory: 64Mi}
            limits: {cpu: 500m, memory: 256Mi}
          securityContext: {allowPrivilegeEscalation: false, readOnlyRootFilesystem: true, capabilities: {drop: [ALL]}}
          livenessProbe:   # the main loop touches /tmp/alive every 5 s
            exec: {command: ["sh", "-c", "test -n \"$(find /tmp/alive -mmin -1 2>/dev/null)\""]}
            initialDelaySeconds: 30
            periodSeconds: 20
          volumeMounts:
            - {name: tmp, mountPath: /tmp}
      volumes:
        - {name: tmp, emptyDir: {}}
---
# Trap generator (009b-R12): suspended CronJob, run by hand with
#   tools/k3s.sh -n ${namespace} create job --from=cronjob/trap-generator trap-generator-manual
apiVersion: batch/v1
kind: CronJob
metadata:
  name: trap-generator
  namespace: ${namespace}
spec:
  schedule: "*/15 * * * *"
  suspend: true
  concurrencyPolicy: Forbid
  successfulJobsHistoryLimit: 2
  failedJobsHistoryLimit: 2
  jobTemplate:
    spec:
      backoffLimit: 1
      activeDeadlineSeconds: 600
      template:
        spec:
          restartPolicy: Never
          automountServiceAccountToken: false
          securityContext: {runAsNonRoot: true, runAsUser: 10001, runAsGroup: 10001, seccompProfile: {type: RuntimeDefault}}
          containers:
            - name: trap-generator
              image: ${trap_generator_image}
              imagePullPolicy: ${image_pull_policy}
              env:
                - {name: S3_ENDPOINT, value: "http://policy-store:9000"}
                - name: S3_ACCESS_KEY
                  valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-user}}
                - name: S3_SECRET_KEY
                  valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-password}}
              resources:
                requests: {cpu: 50m, memory: 64Mi}
                limits: {cpu: 500m, memory: 256Mi}
              securityContext: {allowPrivilegeEscalation: false, readOnlyRootFilesystem: true, capabilities: {drop: [ALL]}}
---
# Approval dashboard (009b-R16). No Service and no Ingress: it listens on loopback inside the Pod, so only a port-forward reaches it:
#   tools/k3s.sh -n ${namespace} port-forward deployment/approval 8080:8080    then open http://127.0.0.1:8080
# Basic auth comes from a Secret created out of band; the password is read from the terminal, not from the shell history:
#   printf 'Password: '; read -rs APPROVAL_PASS; echo
#   printf 'username=<user>\npassword=%s\n' "$APPROVAL_PASS" | tools/k3s.sh -n ${namespace} create secret generic ${approval_secret_name} --from-env-file=/dev/stdin
#   unset APPROVAL_PASS
apiVersion: apps/v1
kind: Deployment
metadata:
  name: approval
  namespace: ${namespace}
  labels: {app: approval}
spec:
  replicas: 1
  strategy: {type: Recreate}
  selector:
    matchLabels: {app: approval}
  template:
    metadata:
      labels: {app: approval}
    spec:
      automountServiceAccountToken: false
      securityContext: {runAsNonRoot: true, runAsUser: 10001, runAsGroup: 10001, seccompProfile: {type: RuntimeDefault}}
      containers:
        - name: approval
          image: ${approval_image}
          imagePullPolicy: ${image_pull_policy}
          env:
            - {name: APPROVAL_BIND, value: 127.0.0.1}
            - {name: APPROVAL_PORT, value: "8080"}
            - {name: S3_ENDPOINT, value: "http://policy-store:9000"}
            - {name: DYNAMODB_ENDPOINT, value: "http://dynamodb:8000"}
            - {name: AWS_DEFAULT_REGION, value: us-east-1}
            - name: APPROVAL_USER
              valueFrom: {secretKeyRef: {name: ${approval_secret_name}, key: username}}
            - name: APPROVAL_PASSWORD
              valueFrom: {secretKeyRef: {name: ${approval_secret_name}, key: password}}
            - name: AWS_ACCESS_KEY_ID   # DynamoDB Local does not check them
              valueFrom: {secretKeyRef: {name: ${ingestion_secret_name}, key: aws-access-key-id}}
            - name: AWS_SECRET_ACCESS_KEY
              valueFrom: {secretKeyRef: {name: ${ingestion_secret_name}, key: aws-secret-access-key}}
            - name: S3_ACCESS_KEY
              valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-user}}
            - name: S3_SECRET_KEY
              valueFrom: {secretKeyRef: {name: ${minio_secret_name}, key: root-password}}
          resources:
            requests: {cpu: 50m, memory: 64Mi}
            limits: {cpu: 500m, memory: 256Mi}
          securityContext: {allowPrivilegeEscalation: false, readOnlyRootFilesystem: true, capabilities: {drop: [ALL]}}
          livenessProbe:   # exec, not tcpSocket: the kubelet cannot reach a loopback listener from outside the Pod
            exec: {command: ["python3", "-c", "import socket; socket.create_connection(('127.0.0.1', 8080), 3)"]}
            initialDelaySeconds: 10
            periodSeconds: 20
            timeoutSeconds: 5
          volumeMounts:
            - {name: tmp, mountPath: /tmp}
      volumes:
        - {name: tmp, emptyDir: {}}
