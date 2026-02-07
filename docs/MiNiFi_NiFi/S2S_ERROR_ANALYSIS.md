# Unsecured Site-to-Site: Error Analysis and Fixes

Observations (from minifi_agent1.log)
- GetFile: “Input Directory ... is not a directory” → container path invalid (/mnt/c/... not mounted).
- Site-to-Site: HTTPClient error code 7 to http://localhost:8080/nifi-api/site-to-site → localhost inside MiNiFi container does not reach NiFi container.
- RPG wiring: “Invalid processor ID found” warnings → config used IDs and malformed fields (e.g., `timeout: 30 success`) and port Properties not required.

Config fixes (applied in bi_s2s_config.yml)
- Use container-local paths:
  - GetFile Input Directory: /opt/minifi/incoming
  - PutFile Directory: /opt/minifi/outgoing
- Reference NiFi via container DNS on a shared network:
  - RPG url: http://nifi:8080/nifi
  - timeout: 30 sec (fix unit/typo)
- Wire Remote Ports by name (not id):
  - Input Ports: name: FromMiNiFiAgent1
  - Output Ports: name: ToMiNiFiAgent1
- Connections reference port names:
  - destination name: FromMiNiFiAgent1
  - source name: ToMiNiFiAgent1
- Use TIMER_DRIVEN for PutFile to avoid event-driven incompatibilities.

Runtime notes
- Create a shared docker network and name the NiFi container “nifi”:
  - `docker network create fleet-net`
  - `docker run --name nifi --network fleet-net -p 8080:8080 apache/nifi:2.6.0`
  - `docker run --name minifi --network fleet-net -v <host>/conf/minifi_cpp/bi_s2s_config.yml:/opt/minifi/minifi-current/conf/config.yml -v <host>/incoming:/opt/minifi/incoming -v <host>/outgoing:/opt/minifi/outgoing apacheminificpp:minimal-0.99.2`
- Ensure NiFi has matching S2S Input/Output Port names (“FromMiNiFiAgent1”, “ToMiNiFiAgent1”) in the target process group.
- If using secured NiFi, switch to HTTPS and configure SSL context; for unsecured, HTTP is fine.

Expected result
- MiNiFi successfully connects to NiFi over HTTP S2S (no error code 7).
- GetFile starts without directory errors; FlowFiles traverse to NiFi input port and back to PutFile.
