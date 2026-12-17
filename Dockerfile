FROM python:3.12-slim-bookworm

ENV PYTHONUNBUFFERED=1

WORKDIR /app

RUN pip install --no-cache-dir bluerobotics-ping

COPY fast_ping.py /app/fast_ping.py
COPY extension /app/extension

EXPOSE 8080/tcp

LABEL version="v0.1.0"

# Reference:
# https://blueos.cloud/docs/blueos/1.2/development/extensions
# https://docs.docker.com/engine/api/v1.41/#tag/Container/operation/ContainerCreate
LABEL permissions='\
{\
  "ExposedPorts": {\
    "8080/tcp": {}\
  },\
  "HostConfig": {\
    "ExtraHosts": ["host.docker.internal:host-gateway"],\
    "PortBindings": {\
      "8080/tcp": [\
        {\
          "HostPort": ""\
        }\
      ]\
    }\
  },\
  "Env": [\
    "PING_HOST=host.docker.internal",\
    "PING_PORT=9090",\
    "MAVLINK2REST_URL=http://host.docker.internal:6040/mavlink",\
    "PING_SERVICE_URL=http://host.docker.internal:9110/v1.0/sensors"\
  ]\
}'
LABEL authors='[\
    {\
        "name": "Clyde McQueen",\
        "email": "clyde@mcqueen.net"\
    }\
]'
LABEL company='{\
    "about": "",\
    "name": "Discovery Bay",\
    "email": "clyde@mcqueen.net"\
}'
LABEL type="device-integration"
LABEL tags='[\
    "sonar",\
    "ping",\
    "surftrak"\
]'
LABEL readme='https://raw.githubusercontent.com/clydemcqueen/fast_ping/{tag}/README.md'
LABEL links='{\
    "website": "https://github.com/clydemcqueen/fast_ping",\
    "support": "https://github.com/clydemcqueen/fast_ping/issues"\
}'
LABEL requirements="core >= 1.1"

ENTRYPOINT ["python", "-m", "extension.server"]
