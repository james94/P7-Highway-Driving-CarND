# MiNiFi C++ Agent(s) to NiFi Integration

## Outline

- **NiFi Registry Deployment**
- **NiFi Deployment**
- **MiNiFi C++ Deployment**

## Docker Network Deployment

~~~bash
docker network create fleet-ne
~~~

## NiFi Registry Deployment

### Build/Deploy NiFi Registry Docker Container

~~~bash
cd ~/src/james/nifi

git branch

# Output: jg_rel/nifi-2.6.0

# We build NiFi docker image and also configure in Unsecured Site To Site if
# AUTH not set; Easier connection to MiNiFi C++ Edge Agents
cd ~/src/james/nifi/nifi-registry/nifi-registry-core/nifi-registry-docker/dockerhub
./DockerBuild.sh

# docker run --name nifi --network fleet-net -p 8080:8080 apache/nifi:2.6.0
# Deploy NiFi Docker Container
./DockerRun.sh
~~~

Heres the output:

~~~bash
ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi/nifi-registry/nifi-registry-core/nifi-registry-docker/dockerhub$ ./DockerRun.sh
Creating network: fleet-net
495e18dc8afcb0a10985f76defa98b241012adf2bc14be0db71b8703dea0af09
Running NiFi Registry:
  Image:    apache/nifi-registry:2.6.0
  Name:     nifi-registry-2.6.0
  Network:  fleet-net
  Volumes:
    flow_storage       -> /home/ubuntu/src/james/nifi/nifi-registry/data/flow_storage
    extension_bundles  -> /home/ubuntu/src/james/nifi/nifi-registry/data/extension_bundles
    database(H2)       -> /home/ubuntu/src/james/nifi/nifi-registry/data/database
  Ports:
    HTTP:  18080  | HTTPS: 18443
8d665b5f5ceb4e3eb106fa5acf5ad0ee5bd76c2684dc550988b51833ce7eb193
NiFi Registry started. UI: http://localhost:18080/nifi-registry
In NiFi UI: Versioned Flows -> Manage Registries -> Add Registry:
  URL: http://nifi-registry:18080/nifi-registry
~~~

## NiFi Deployment

### Build NiFi Docker Image

~~~bash
cd ~/src/james/nifi

git branch

# Output: jg_rel/nifi-2.6.0

# We build NiFi docker image and also configure in Unsecured Site To Site if
# AUTH not set; Easier connection to MiNiFi C++ Edge Agents
cd ~/src/james/nifi/nifi-docker/dockerhub
./DockerBuild.sh

# docker run --name nifi --network fleet-net -p 8080:8080 apache/nifi:2.6.0
# Deploy NiFi Docker Container
./DockerRun.sh
~~~

Access Unsecured Site To Site NiFi: http://localhost:8080/nifi/

Access Secured Site To Site NiFi: https://localhost:8443/nifi/

- NOTE: This Secured NiFi requires login. It also enables sending/receiving
data from NiFi and MiNiFi C++ securely.

~~~bash
Running NiFi:
  Image:    apache/nifi:2.6.0
  Name:     nifi-2.6.0
  Network:  fleet-net
  Volumes:
    logs                -> /home/ubuntu/src/james/nifi/nifi-docker/data/logs
    database_repository -> /home/ubuntu/src/james/nifi/nifi-docker/data/database_repository
    flowfile_repository -> /home/ubuntu/src/james/nifi/nifi-docker/data/flowfile_repository
    content_repository  -> /home/ubuntu/src/james/nifi/nifi-docker/data/content_repository
    provenance_repo     -> /home/ubuntu/src/james/nifi/nifi-docker/data/provenance_repository
    state               -> /home/ubuntu/src/james/nifi/nifi-docker/data/state
    python_extensions   -> /home/ubuntu/src/james/nifi/nifi-extension-bundles/nifi-py4j-extension-bundle/nifi-python-test-extensions/src/main/resources/extensions
    nar_extensions      -> /home/ubuntu/src/james/nifi/nifi-docker/data/nar_extensions
  Ports:
    HTTP UI: 8080
    S2S RAW: 10000  | Debug: 8000
4246d47bd2af32422403d1f62de616344fd55ae48e5f918e3f66014201cb5dfe
NiFi UI:  http://localhost:8080/nifi
Site-to-Site RAW: 10000
~~~

## MiNiFi C++ Deployment

Prerequisites:

~~~bash
sudo apt -y install cmake
~~~

### Build Minimal MiNiFi C++

We generate cmake build files for MiNiFi configured for Docker Build:

~~~bash
cd ~/src/james/nifi-minifi-cpp/

mkdir build
cd build

cmake -DDOCKER_BUILD_ONLY=ON ..
~~~

Heres the output:

~~~log
ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi-minifi-cpp/build$ cmake -DDOCKER_BUILD_ONLY=ON ..
-- The C compiler identification is GNU 13.3.0
-- The CXX compiler identification is GNU 13.3.0
-- Detecting C compiler ABI info
-- Detecting C compiler ABI info - done
-- Check for working C compiler: /usr/bin/cc - skipped
-- Detecting C compile features
-- Detecting C compile features - done
-- Detecting CXX compiler ABI info
-- Detecting CXX compiler ABI info - done
-- Check for working CXX compiler: /usr/bin/c++ - skipped
-- Detecting CXX compile features
-- Detecting CXX compile features - done
--   MiNiFi Option: AWS_ENABLE_UNITY_BUILD: ON
--   MiNiFi Option: BUILD_ROCKSDB: ON
--   MiNiFi Option: BUILD_SHARED_LIBS: OFF
--   MiNiFi Option: CI_BUILD: OFF
--   MiNiFi Option: CUSTOM_MALLOC: OFF
--   MiNiFi Option: DOCKER_BUILD_ONLY: ON
--   MiNiFi Option: DOCKER_CREATE_RPM: ON
--   MiNiFi Option: DOCKER_PUSH: OFF
--   MiNiFi Option: DOCKER_SKIP_TESTS: ON
--   MiNiFi Option: ENABLE_ALL: OFF
--   MiNiFi Option: ENABLE_AWS: ON
--   MiNiFi Option: ENABLE_AZURE: ON
--   MiNiFi Option: ENABLE_BUSTACHE: OFF
--   MiNiFi Option: ENABLE_BZIP2: ON
--   MiNiFi Option: ENABLE_CIVET: ON
--   MiNiFi Option: ENABLE_CONTROLLER: ON
--   MiNiFi Option: ENABLE_COUCHBASE: ON
--   MiNiFi Option: ENABLE_ELASTICSEARCH: ON
--   MiNiFi Option: ENABLE_ENCRYPT_CONFIG: ON
--   MiNiFi Option: ENABLE_EXECUTE_PROCESS: OFF
--   MiNiFi Option: ENABLE_EXPRESSION_LANGUAGE: ON
--   MiNiFi Option: ENABLE_GCP: ON
--   MiNiFi Option: ENABLE_GRAFANA_LOKI: ON
--   MiNiFi Option: ENABLE_GRPC_FOR_LOKI: ON
--   MiNiFi Option: ENABLE_KAFKA: ON
--   MiNiFi Option: ENABLE_KUBERNETES: ON
--   MiNiFi Option: ENABLE_LIBARCHIVE: ON
--   MiNiFi Option: ENABLE_LLAMACPP: ON
--   MiNiFi Option: ENABLE_LUA_SCRIPTING: ON
--   MiNiFi Option: ENABLE_LZMA: ON
--   MiNiFi Option: ENABLE_MQTT: ON
--   MiNiFi Option: ENABLE_OPC: ON
--   MiNiFi Option: ENABLE_OPENCV: OFF
--   MiNiFi Option: ENABLE_OPS: ON
--   MiNiFi Option: ENABLE_PROCFS: ON
--   MiNiFi Option: ENABLE_PROMETHEUS: ON
--   MiNiFi Option: ENABLE_PYTHON_SCRIPTING: ON
--   MiNiFi Option: ENABLE_ROCKSDB: ON
--   MiNiFi Option: ENABLE_SFTP: OFF
--   MiNiFi Option: ENABLE_SPLUNK: ON
--   MiNiFi Option: ENABLE_SQL: ON
--   MiNiFi Option: ENABLE_SYSTEMD: ON
--   MiNiFi Option: ENABLE_TEST_PROCESSORS: OFF
--   MiNiFi Option: FORCE_COLORED_OUTPUT: ON
--   MiNiFi Option: LIBC_STATIC: OFF
--   MiNiFi Option: MINIFI_ADVANCED_ASAN_BUILD: OFF
--   MiNiFi Option: MINIFI_ADVANCED_CODE_COVERAGE: OFF
--   MiNiFi Option: MINIFI_ADVANCED_LINK_TIME_OPTIMIZATION: OFF
--   MiNiFi Option: MINIFI_BZIP2_SOURCE: BUILD
--   MiNiFi Option: MINIFI_CATCH2_SOURCE: BUILD
--   MiNiFi Option: MINIFI_CIVETWEB_SOURCE: BUILD
--   MiNiFi Option: MINIFI_FAIL_ON_WARNINGS: OFF
--   MiNiFi Option: MINIFI_FMT_SOURCE: BUILD
--   MiNiFi Option: MINIFI_LIBCURL_SOURCE: BUILD
--   MiNiFi Option: MINIFI_LIBXML2_SOURCE: BUILD
--   MiNiFi Option: MINIFI_OPENSSL_SOURCE: BUILD
--   MiNiFi Option: MINIFI_PACKAGING_TYPE: TGZ
--   MiNiFi Option: MINIFI_PERFORMANCE_TESTS: OFF
--   MiNiFi Option: MINIFI_ROCKSDB_SOURCE: BUILD
--   MiNiFi Option: MINIFI_SPDLOG_SOURCE: BUILD
--   MiNiFi Option: MINIFI_USE_REAL_ODBC_TEST_DRIVER: OFF
--   MiNiFi Option: MINIFI_ZLIB_SOURCE: BUILD
--   MiNiFi Option: MINIFI_ZSTD_SOURCE: BUILD
--   MiNiFi Option: PORTABLE: ON
--   MiNiFi Option: SKIP_TESTS: OFF
--   MiNiFi Option: STATIC_BUILD:
--   MiNiFi Option: USE_SHARED_LIBS: ON
-- Configuring done (1.5s)
-- Generating done (0.0s)
-- Build files have been written to: /home/ubuntu/src/james/nifi-minifi-cpp/build
~~~

We configure cmake to use Docker to build MiNiFi C++ docker minimal:

~~~bash
make docker-minimal
~~~

Heres the output:

~~~bash
ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi-minifi-cpp/build$ make docker-minimal
NiFi-MiNiFi-CPP Version: 0.99.2
docker buildx build --build-arg MINIFI_OPTIONS=-DENABLE_OPC=OFF -DENABLE_SYSTEMD=OFF -DENABLE_CIVET=OFF -DENABLE_SQL=OFF -DENABLE_MQTT=OFF -DENABLE_KAFKA=OFF -DENABLE_LUA_SCRIPTING=OFF -DENABLE_PYTHON_SCRIPTING=OFF -DENABLE_AWS=OFF -DENABLE_AZURE=OFF -DENABLE_ENCRYPT_CONFIG=OFF -DENABLE_SPLUNK=OFF -DENABLE_ELASTICSEARCH=OFF -DENABLE_GCP=OFF -DENABLE_KUBERNETES=OFF -DENABLE_PROMETHEUS=OFF -DENABLE_GRPC_FOR_LOKI=OFF -DENABLE_PROCFS=OFF -DENABLE_OPENCV=OFF -DENABLE_BUSTACHE=OFF -DENABLE_SFTP=OFF -DENABLE_COUCHBASE=OFF -DENABLE_TEST_PROCESSORS=OFF -DENABLE_ROCKSDB=ON -DENABLE_LIBARCHIVE=ON -DENABLE_EXPRESSION_LANGUAGE=ON -DENABLE_LZMA=ON -DENABLE_BZIP2=ON -DCI_BUILD=OFF --build-arg UID=1000 --build-arg GID=1000 --build-arg MINIFI_VERSION=0.99.2 --build-arg DUMP_LOCATION= --build-arg DISTRO_NAME= --build-arg DOCKER_SKIP_TESTS=ON --build-arg DOCKER_CREATE_RPM=ON --build-arg CMAKE_BUILD_TYPE=Release -f Dockerfile --load -t apacheminificpp:minimal-0.99.2 ..
[+] Building 602.1s (17/17) FINISHED                                                                                      docker:default
 => [internal] load build definition from Dockerfile                                                                                0.0s
 => => transferring dockerfile: 3.59kB                                                                                              0.0s
 => [internal] load metadata for docker.io/library/alpine:3.19.1                                                                    1.8s
 => [internal] load .dockerignore                                                                                                   0.0s
 => => transferring context: 1.52kB                                                                                                 0.0s
 => [build 1/7] FROM docker.io/library/alpine:3.19.1@sha256:c5b1261d6d3e43071626931fc004f70149baeba2c8ec672bd4f27761f8e1ad6b        0.6s
 => => resolve docker.io/library/alpine:3.19.1@sha256:c5b1261d6d3e43071626931fc004f70149baeba2c8ec672bd4f27761f8e1ad6b              0.0s
 => => sha256:4abcf20661432fb2d719aaf90656f55c287f8ca915dc1c92ec14ff61e67fbaf8 3.41MB / 3.41MB                                      0.5s
 => => extracting sha256:4abcf20661432fb2d719aaf90656f55c287f8ca915dc1c92ec14ff61e67fbaf8                                           0.1s
 => [internal] load build context                                                                                                   0.3s
 => => transferring context: 13.53MB                                                                                                0.2s
 => [release 2/6] RUN echo 'http://dl-cdn.alpinelinux.org/alpine/edge/testing' >> /etc/apk/repositories                             0.4s
 => [build 2/7] RUN apk --no-cache add gcc   g++   make   bash   bison   flex   flex-dev   linux-headers   autoconf   automake     14.8s
 => [release 3/6] RUN addgroup -g 1000 minificpp && adduser -u 1000 -D -G minificpp -g "" minificpp &&     install -d -o minificpp  3.8s
 => [build 3/7] RUN addgroup -g 1000 minificpp && adduser -u 1000 -D -G minificpp -g "" minificpp &&     install -d -o minificpp -  0.4s
 => [build 4/7] COPY --chown=minificpp:minificpp . /opt/minifi                                                                      0.2s
 => [build 5/7] RUN mkdir /opt/minifi/build                                                                                         0.3s
 => [build 6/7] WORKDIR /opt/minifi/build                                                                                           0.0s
 => [build 7/7] RUN export PATH=/usr/lib64/ccache/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin &&     export  580.1s
 => [release 4/6] COPY --from=build --chown=minificpp:minificpp /opt/minifi/nifi-minifi-cpp-0.99.2 /opt/minifi/minifi-current       0.1s
 => [release 5/6] COPY --from=build --chown=minificpp:minificpp /opt/minifi/docker/conf/minifi-log.properties /opt/minifi/minifi-c  0.0s
 => [release 6/6] WORKDIR /opt/minifi/minifi-current                                                                                0.0s
 => exporting to image                                                                                                              3.0s
 => => exporting layers                                                                                                             2.6s
 => => exporting manifest sha256:b7420406c50b5614a01d569bd080ba96c773f5f7a51204cdb99c16746460bc77                                   0.0s
 => => exporting config sha256:117653372ccd75ced8292c1cd67ed7395813eb708419e66fc0606dc1410d198e                                     0.0s
 => => exporting attestation manifest sha256:6e7ff98b0afcb08905fcccc6732a7a3626ebcfc59c85a41ce7c568ad5a26195b                       0.0s
 => => exporting manifest list sha256:9f93ce98d5c8ea952e430edf81be0f966ace61e3186e1a5eca3faec9b7a873cd                              0.0s
 => => naming to docker.io/library/apacheminificpp:minimal-0.99.2                                                                   0.0s
 => => unpacking to docker.io/library/apacheminificpp:minimal-0.99.2                                                                0.4s
Built target docker-minimal
~~~

Launch MiNiFi C++ Agent Docker container, heres the output:

~~~bash
ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi-minifi-cpp/docker$ ./DockerRun.sh
Running MiNiFi C++:
  Image:    apacheminificpp:minimal-0.99.2
  Name:     minifi-cpp-minimal-0.99.2
  Network:  fleet-net
  Volumes:
    data                -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data
    logs                -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/logs
    flowfile_repository -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/flowfile_repository
    content_repository  -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/content_repository
    provenance_repo     -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/provenance_repository
  Ports:    none (MiNiFi has no UI by default)
c52cd7977817b6823dbb90408fa4d797256841a6684b3f5c306ce5ad71edd21c
MiNiFi C++ started. Config directory mounted at: /home/ubuntu/src/james/nifi-minifi-cpp/conf
Hint: Set Remote Processing Group target to nifi-2.6.0:10000 for RAW S2S in config.yml
~~~

### Launch MiNiFi C++ Agent Docker Container

After building MiNiFi C++ Docker Image using CMake's make, we can now launch our MiNiFi C++ Docker Container using make command:

~~~bash
# Earlier we generated all the necessary build files for MiNiFi C++ through CMake ... related command.

cd ~/src/james/nifi-minifi-cpp/

# Like Docker Build Only, should I have a specific Docker Run Only?
mkdir deploy
cd deploy
cmake -DDOCKER_RUN_ONLY=ON ..

export MINIFI_FLOW_CONFIG="/home/ubuntu/src/james/nifi-minifi-cpp/examples/bi_s2s_config.yml"

cmake -DMINIFI_FLOW_CONFIG="/home/ubuntu/src/james/nifi-minifi-cpp/examples/bi_s2s_config.yml" \
-DDOCKER_RUN_ONLY=ON ..

# cmake -DMINIFI_FLOW_CONFIG="/home/ubuntu/src/james/nifi-minifi-cpp/examples/bi_s2s_config.yml" \
# -DMINIFI_MINIFI_PROPERTIES=/abs/path/minifi.properties \
# -DDOCKER_RUN_ONLY=ON ..
~~~

Heres the output:

~~~bash
ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi-minifi-cpp/deploy$ cmake -DDOCKER_RUN_ONLY=ON ..
--   MiNiFi Option: AWS_ENABLE_UNITY_BUILD: ON
--   MiNiFi Option: BUILD_ROCKSDB: ON
--   MiNiFi Option: BUILD_SHARED_LIBS: OFF
--   MiNiFi Option: CI_BUILD: OFF
--   MiNiFi Option: CUSTOM_MALLOC: OFF
--   MiNiFi Option: DOCKER_BUILD_ONLY: OFF
--   MiNiFi Option: DOCKER_CREATE_RPM: ON
--   MiNiFi Option: DOCKER_PUSH: OFF
--   MiNiFi Option: DOCKER_RUN_ONLY: ON
--   MiNiFi Option: DOCKER_SKIP_TESTS: ON
--   MiNiFi Option: ENABLE_ALL: OFF
--   MiNiFi Option: ENABLE_AWS: ON
--   MiNiFi Option: ENABLE_AZURE: ON
--   MiNiFi Option: ENABLE_BUSTACHE: OFF
--   MiNiFi Option: ENABLE_BZIP2: ON
--   MiNiFi Option: ENABLE_CIVET: ON
--   MiNiFi Option: ENABLE_CONTROLLER: ON
--   MiNiFi Option: ENABLE_COUCHBASE: ON
--   MiNiFi Option: ENABLE_ELASTICSEARCH: ON
--   MiNiFi Option: ENABLE_ENCRYPT_CONFIG: ON
--   MiNiFi Option: ENABLE_EXECUTE_PROCESS: OFF
--   MiNiFi Option: ENABLE_EXPRESSION_LANGUAGE: ON
--   MiNiFi Option: ENABLE_GCP: ON
--   MiNiFi Option: ENABLE_GRAFANA_LOKI: ON
--   MiNiFi Option: ENABLE_GRPC_FOR_LOKI: ON
--   MiNiFi Option: ENABLE_KAFKA: ON
--   MiNiFi Option: ENABLE_KUBERNETES: ON
--   MiNiFi Option: ENABLE_LIBARCHIVE: ON
--   MiNiFi Option: ENABLE_LLAMACPP: ON
--   MiNiFi Option: ENABLE_LUA_SCRIPTING: ON
--   MiNiFi Option: ENABLE_LZMA: ON
--   MiNiFi Option: ENABLE_MQTT: ON
--   MiNiFi Option: ENABLE_OPC: ON
--   MiNiFi Option: ENABLE_OPENCV: OFF
--   MiNiFi Option: ENABLE_OPS: ON
--   MiNiFi Option: ENABLE_PROCFS: ON
--   MiNiFi Option: ENABLE_PROMETHEUS: ON
--   MiNiFi Option: ENABLE_PYTHON_SCRIPTING: ON
--   MiNiFi Option: ENABLE_ROCKSDB: ON
--   MiNiFi Option: ENABLE_SFTP: OFF
--   MiNiFi Option: ENABLE_SPLUNK: ON
--   MiNiFi Option: ENABLE_SQL: ON
--   MiNiFi Option: ENABLE_SYSTEMD: ON
--   MiNiFi Option: ENABLE_TEST_PROCESSORS: OFF
--   MiNiFi Option: FORCE_COLORED_OUTPUT: ON
--   MiNiFi Option: LIBC_STATIC: OFF
--   MiNiFi Option: MINIFI_ADVANCED_ASAN_BUILD: OFF
--   MiNiFi Option: MINIFI_ADVANCED_CODE_COVERAGE: OFF
--   MiNiFi Option: MINIFI_ADVANCED_LINK_TIME_OPTIMIZATION: OFF
--   MiNiFi Option: MINIFI_BZIP2_SOURCE: BUILD
--   MiNiFi Option: MINIFI_CATCH2_SOURCE: BUILD
--   MiNiFi Option: MINIFI_CIVETWEB_SOURCE: BUILD
--   MiNiFi Option: MINIFI_FAIL_ON_WARNINGS: OFF
--   MiNiFi Option: MINIFI_FMT_SOURCE: BUILD
--   MiNiFi Option: MINIFI_LIBCURL_SOURCE: BUILD
--   MiNiFi Option: MINIFI_LIBXML2_SOURCE: BUILD
--   MiNiFi Option: MINIFI_OPENSSL_SOURCE: BUILD
--   MiNiFi Option: MINIFI_PACKAGING_TYPE: TGZ
--   MiNiFi Option: MINIFI_PERFORMANCE_TESTS: OFF
--   MiNiFi Option: MINIFI_ROCKSDB_SOURCE: BUILD
--   MiNiFi Option: MINIFI_SPDLOG_SOURCE: BUILD
--   MiNiFi Option: MINIFI_USE_REAL_ODBC_TEST_DRIVER: OFF
--   MiNiFi Option: MINIFI_ZLIB_SOURCE: BUILD
--   MiNiFi Option: MINIFI_ZSTD_SOURCE: BUILD
--   MiNiFi Option: PORTABLE: ON
--   MiNiFi Option: SKIP_TESTS: OFF
--   MiNiFi Option: STATIC_BUILD:
--   MiNiFi Option: USE_SHARED_LIBS: ON
-- DOCKER_RUN_ONLY is ON: skipping MiNiFi C++ source build; Docker run targets are available.
-- Configuring done (0.0s)
-- Generating done (0.0s)
-- Build files have been written to: /home/ubuntu/src/james/nifi-minifi-cpp/deploy
~~~

Now lets use CMake's make to deploy the MiNiFi C++ Docker container:

~~~bash
# export MINIFI_MINIFI_PROPERTIES=/abs/path/to/minifi.properties

# export MINIFI_FLOW_CONFIG=/mnt/c/src/james/P7-Highway-Driving-CarND/conf/minifi_cpp/bi_s2s_config.yml && \
# export MINIFI_FLOW_CONFIG="/home/ubuntu/src/james/nifi-minifi-cpp/examples/bi_s2s_config.yml"
make docker-run-minimal



    docker-run-minimal
    # COMMAND ${CMAKE_COMMAND} -E env ${_RUN_ENV_ARGS}
    #         ${_RUN_SHELL} ${_RUN_SHELL_ARGS} ${CMAKE_SOURCE_DIR}/docker/DockerRun.sh
    #         ${_RUN_FLAG_ARGS}
    #         --prefix minimal
    #         --version ${PROJECT_VERSION_STR}


cd ~/src/james/nifi-minifi-cpp/docker

./DockerRun.sh --privileged --version 0.99.2 --prefix minimal --flow-config "/home/ubuntu/src/james/nifi-minifi-cpp/examples/bi_s2s_config.yml"
~~~

When I tried to launch MiNiFi C++ Docker container, I got the following permission issue:

~~~bash
# ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi-minifi-cpp/docker$ ./DockerRun.sh --version 0.99.2 --prefix minimal
Running MiNiFi C++:
  Image:    apacheminificpp:minimal-0.99.2
  Name:     minifi-cpp-minimal-0.99.2
  Network:  fleet-net
  Tag from build params: prefix='minimal' distro='' version='0.99.2' build=''
  Volumes:
    conf                -> /home/ubuntu/src/james/nifi-minifi-cpp/conf
    logs                -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/logs
    flowfile_repository -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/flowfile_repository
    content_repository  -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/content_repository
    provenance_repo     -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/provenance_repository
  Ports:    none (MiNiFi has no UI by default)
35008b135c4fec9f0e7f59325534be70ff871d62998cc6bf89205356346dac70
MiNiFi C++ started. Config directory mounted at: /home/ubuntu/src/james/nifi-minifi-cpp/conf
Hint: Set Remote Processing Group target to nifi-2.6.0:10000 for RAW S2S in config.yml
~~~

Here was a secondary MiNiFi C++ launched:

~~~bash
ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi-minifi-cpp/docker$ ./DockerRun.sh --version 0.99.2 --prefix minimal
Running MiNiFi C++:
  Image:    apacheminificpp:minimal-0.99.2
  Name:     minifi-cpp-minimal-0.99.2
  Network:  fleet-net
  Tag from build params: prefix='minimal' distro='' version='0.99.2' build=''
  Volumes:
    conf                -> /home/ubuntu/src/james/nifi-minifi-cpp/conf
    logs                -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/logs
    flowfile_repository -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/flowfile_repository
    content_repository  -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/content_repository
    provenance_repo     -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/provenance_repository
  Ports:    none (MiNiFi has no UI by default)
b42ea5f6a1c0b42b95e453b7db7c8632a79a2bdd9fc96b31ab61d170f9462965
MiNiFi C++ started. Config directory mounted at: /home/ubuntu/src/james/nifi-minifi-cpp/conf
Hint: Set Remote Processing Group target to nifi-2.6.0:10000 for RAW S2S in config.yml
~~~

Here was the logs:

~~~bash
ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi-minifi-cpp/docker$ docker logs minifi-cpp-minimal-0.99.2
[2026-01-25 09:03:48.048] [main] [info] Found MINIFI_HOME=/opt/minifi/nifi-minifi-cpp-0.99.2 in environment
[2026-01-25 09:03:48.048] [main] [info] /opt/minifi/nifi-minifi-cpp-0.99.2 is not a valid MINIFI_HOME, because there is no conf/minifi.properties file in it.
[2026-01-25 09:03:48.048] [main] [error] Cannot find a valid MINIFI_HOME containing a conf/minifi.properties file in it. Please set MINIFI_HOME or run minifi from a valid location.
[2026-01-25 09:03:48.049] [main] [info] Runtime was 232.60µs
~~~

**Here was the third time I launched MiNiFi C++ from DockerRun.sh updates:**

- NOTE: I am able to deploy MiNiFi C++ Agent Docker Container and it stays running.
- Initially, I use default config.yml, butI can try my specific config.yml files like Bi S2S
- I can also try my own minifi.properties.

~~~bash
ubuntu@DESKTOP-B7FMDT9:~/src/james/nifi-minifi-cpp/docker$ ./DockerRun.sh --version 0.99.2 --prefix minimal
Running MiNiFi C++:
  Image:    apacheminificpp:minimal-0.99.2
  Name:     minifi-cpp-minimal-0.99.2
  Network:  fleet-net
  Tag from build params: prefix='minimal' distro='' version='0.99.2' build=''
  Volumes:
    logs                -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/logs
    flowfile_repository -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/flowfile_repository
    content_repository  -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/content_repository
    provenance_repo     -> /home/ubuntu/src/james/nifi-minifi-cpp/minifi-data/provenance_repository
  Ports:    none (MiNiFi has no UI by default)
8298a5bec41e9b1e3b966d4eec642d10d360ca7d9c152dea62a5994bcf23aa2f
MiNiFi C++ started. Config directory mounted at: /home/ubuntu/src/james/nifi-minifi-cpp/conf
Hint: Set Remote Processing Group target to nifi-2.6.0:10000 for RAW S2S in config.yml
~~~

Here was the latest time I launched MiNiFi C++ Edge Agent docker container:

~~~bash
cd ~/src/james/nifi-minifi-cpp/docker

./DockerRun.sh --version 1.0.0 --prefix minimal --flow-config "/home/ubuntu/src/james/nifi-minifi-cpp/examples/bi_s2s_config.yml"
~~~

Manually Launch MiNiFi C++ Agent Docker Container:

~~~bash
# Manually Launch MiNiFi C++ Agent Docker Container
docker run \
-v ~/Development/apache/nifi-minifi-cpp/conf/config.yml:/opt/minifi/minifi-current/conf/config.yml \
-v ~/Development/apache/nifi-minifi-cpp/conf/minifi.properties:/opt/minifi/minifi-current/conf/minifi.properties apache/nifi-minifi-cpp


docker run \
-v /mnt/c/src/james/P7-Highway-Driving-CarND/conf/minifi_cpp/bi_s2s_config.yml:/opt/minifi/minifi-current/conf/config.yml \
apacheminificpp:minimal-0.99.2

~~~

**NOTE**: we are researching **Bidirectional Site-To-Site Communication** between MiNiFi C++ Edge Agent and NiFi.

Here are both MiNiFi C++ and NiFi Docker Images:

~~~bash
docker images

# output
REPOSITORY        TAG              IMAGE ID       CREATED         SIZE
apache/nifi-registry   2.6.0            08bf36515a74   55 seconds ago   752MB
apache/nifi            2.6.0            eb537fdacd67   18 hours ago     2.23GB
apacheminificpp        minimal-0.99.2   9f93ce98d5c8   42 hours ago     113MB
~~~

Here are the Docker containers running:

~~~bash
CONTAINER ID   IMAGE                            COMMAND                 CREATED              STATUS              PORTS                                                                                NAMES
c52cd7977817   apacheminificpp:minimal-0.99.2   "./bin/minifi.sh run"   About a minute ago   Up About a minute                                                                                        minifi-cpp-minimal-0.99.2
4246d47bd2af   apache/nifi:2.6.0                "../scripts/start.sh"   3 hours ago          Up 3 hours          0.0.0.0:8000->8000/tcp, 0.0.0.0:8080->8080/tcp, 0.0.0.0:10000->10000/tcp, 8443/tcp   nifi-2.6.0
367582e45dda   apache/nifi-registry:2.6.0       "../scripts/start.sh"   4 hours ago          Up 4 hours          0.0.0.0:18080->18080/tcp, 0.0.0.0:18443->18443/tcp                                   nifi-registry-2.6.0
~~~

## Appendix

Copy over NiFi properties from container to host:

~~~bash
cd /mnt/c/src/james/P7-Highway-Driving-CarND/conf/nifi
docker cp nifi-2.6.0:/opt/nifi/nifi-current/conf/nifi.properties .



~~~

~~~bash
docker rmi <image_id>

# Remove docker build cache, remove dangling build cache
docker builder prune --all
~~~


