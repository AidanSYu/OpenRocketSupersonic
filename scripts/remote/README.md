# Remote test runners

Developer tooling for running the Gradle test suite on faster machines over ssh. Nothing
here is used by the build itself.

* `orp-remote <host> <checkout> [gradle args]` syncs a checkout (uncommitted changes
  included, without `.git`, build output or PDFs) to `<host>:~/orp/<slot>/`, runs
  `./gradlew` there headless and copies the JUnit XML, reports and `core/build/test-output`
  back to `build/remote-results/`.
* `orp-shard <checkout> [gradle args]` splits one `:core:test` run across several hosts,
  assigning test classes longest-first by their measured durations (refreshed from each
  run's JUnit XML), and runs the shards concurrently.

Hosts are ssh destinations (aliases from `~/.ssh/config` work). Configure them with
environment variables, using the upper-cased host name:

```sh
export ORP_BUILDHOST_FORKS=20 ORP_BUILDHOST_HEAP=6g ORP_BUILDHOST_JAVA='$HOME/.jdks/jdk-17/Contents/Home'
export ORP_BUILDHOST2_SSH='-J buildhost' ORP_BUILDHOST2_FORKS=16 ORP_BUILDHOST2_HEAP=3g ORP_BUILDHOST2_OFFLINE=1
export ORP_SHARD_HOSTS='buildhost:1.0 buildhost2:0.8'     # host:relative core speed
scripts/remote/orp-shard . -Pslow
```

Remote hosts need a JDK 17+ and either internet access or a pre-populated `~/.gradle`
(then set `ORP_<HOST>_OFFLINE=1`). When several people share a host, pass a smaller
`-PtestForks`.
