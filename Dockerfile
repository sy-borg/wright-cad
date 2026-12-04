# Hosted engine image.
#
# The cloud gateway spawns one of these per project and mounts a single project
# directory at /workspace. The engine is started with --workspace, so every
# file command is confined to that directory; the container is the OS-level
# boundary around it.
#
#   docker build -t wright-engine:dev .
#   docker run --rm -p 7860:7860 -v "$PWD/project:/workspace" wright-engine:dev
#
# The image runs unprivileged (uid 10001) and has no network dependencies.
# Mount a directory the container user can write; `wright` creates missing
# subdirectories (e.g. exports/) on demand.

# syntax=docker/dockerfile:1

FROM rust:1.100-bookworm AS build
WORKDIR /src
COPY Cargo.toml Cargo.lock ./
COPY crates ./crates
RUN cargo build --release --locked -p wright-server
RUN strip /src/target/release/wright

FROM debian:bookworm-slim
RUN useradd --system --uid 10001 --home-dir /workspace --shell /usr/sbin/nologin wright \
    && mkdir -p /workspace \
    && chown wright:wright /workspace
COPY --from=build /src/target/release/wright /usr/local/bin/wright

USER wright
WORKDIR /workspace
EXPOSE 7860

ENTRYPOINT ["wright"]
CMD ["--tcp", "7860", "--bind", "0.0.0.0", "--workspace", "/workspace"]
