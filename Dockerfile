# ── Stage 1: Build spot from source ──────────────────────────────────────────
FROM ubuntu:22.04 AS spot-builder

ARG SPOT_VERSION="2.14.1"

RUN apt-get update && apt-get install -y --no-install-recommends \
    wget \
    ca-certificates \
    build-essential \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /spot && \
    cd /spot && \
    wget https://www.lrde.epita.fr/dload/spot/spot-${SPOT_VERSION}.tar.gz && \
    tar -xvzf spot-${SPOT_VERSION}.tar.gz && \
    cd spot-${SPOT_VERSION} && \
    ./configure --disable-python && \
    make -j$(nproc) && \
    make install && \
    ldconfig && \
    cd / && \
    rm -rf /spot


# ── Stage 2: Runtime image ────────────────────────────────────────────────────
FROM ubuntu:22.04

# env variables for git information inside container
ARG GIT_COMMIT_HASH=unknown
ARG GIT_COMMIT_DATE=unknown
ARG GIT_COMMIT_MESSAGE=unknown
ARG GIT_BRANCH=unknown
ARG IMAGE_TAG=unknown

ENV IMAGE_TAG=${IMAGE_TAG}
ENV GIT_COMMIT_HASH=${GIT_COMMIT_HASH}
ENV GIT_COMMIT_DATE=${GIT_COMMIT_DATE}
ENV GIT_COMMIT_MESSAGE=${GIT_COMMIT_MESSAGE}
ENV GIT_BRANCH=${GIT_BRANCH}

# Copy spot installation from builder
COPY --from=spot-builder /usr/local /usr/local

# System dependencies (matches README + typical C++ build requirements)
RUN apt-get update && apt-get install -y --no-install-recommends \
    # Build tools
    build-essential \
    gcc-10 \
    g++-10 \
    cmake \
    ninja-build \
    git \
    wget \
    ca-certificates \
    # needed for entrypoint script to reap zombie processes when running as non-root
    tini \
    # Project C++ dependencies
    libomp-dev \
    libboost-all-dev \
    libeigen3-dev \
    libyaml-cpp-dev \
    libspdlog-dev \
    pybind11-dev \
    libgtest-dev \
    libgmock-dev \
    # Python
    python3.10 \
    python3.10-dev \
    python3.10-venv \
    python3-pip \
    && ldconfig \
    && rm -rf /var/lib/apt/lists/*

# Install uv (fast Python package manager, as per README)
RUN pip install --no-cache-dir uv

# Set Python 3.10 as default
RUN update-alternatives --install /usr/bin/python3 python3 /usr/bin/python3.10 1 && \
    update-alternatives --install /usr/bin/python  python  /usr/bin/python3.10 1

WORKDIR /app

# Copy the full project (needed for pip install -v . which builds C++ extensions)
COPY . .

# Make the whole app dir writable by any user so the entrypoint can swap config.py
# when the container runs as the host user (non-root)
RUN chmod -R a+w /app

# Install the package with all its dependencies
# uv pip install respects pyproject.toml; --system targets the system Python
# Set compiler versions for C++ extension builds
ENV CXX=/usr/bin/g++-10
ENV CC=/usr/bin/gcc-10
RUN uv pip install --system -v .

# Ensure spot shared libs are found at runtime
ENV LD_LIBRARY_PATH="/usr/local/lib:${LD_LIBRARY_PATH}"
ENV PYTHONPATH="/app/src:${PYTHONPATH}"

# ── Non-root user compatibility ──────────────────────────────────────────────
# When running as a host UID (e.g. user: "8986:8986"), that UID won't exist in
# /etc/passwd, causing torch/getpass to crash. We make /etc/passwd writable so
# the entrypoint can insert a dynamic entry at runtime.
RUN chmod a+w /etc/passwd

# Point all tool caches to /tmp which is always writable by any user
ENV HOME="/tmp/home"
ENV MPLCONFIGDIR="/tmp/matplotlib"
ENV TORCH_HOME="/tmp/torch"
ENV TORCHINDUCTOR_CACHE_DIR="/tmp/torchinductor"
ENV XDG_CACHE_HOME="/tmp/cache"

RUN mkdir -p /tmp/home /tmp/matplotlib /tmp/torch /tmp/torchinductor /tmp/cache && \
    chmod -R a+w /tmp/home /tmp/matplotlib /tmp/torch /tmp/torchinductor /tmp/cache

# Copy and register the entrypoint script
COPY docker-entrypoint.sh /usr/local/bin/docker-entrypoint.sh
RUN chmod +x /usr/local/bin/docker-entrypoint.sh

# Create directories mirroring the local repo layout so relative paths resolve
# identically to running scripts from the repo root locally.
# WORKDIR is /app, so relative path "data/..." -> /app/data/...
#                    relative path "scenarios/" -> /app/scenarios/
#                    relative path "runs/"      -> /app/runs/
RUN mkdir -p \
    /app/data/trajectories/dataframes \
    /app/data/networks \
    /app/scenarios \
    /app/runs

# External config (copied over bundled config.py at startup if present)
ENV EXTERNAL_CONFIG="/config/config.py"

# Usage examples:
#
#   # Default (otf_extraction.py), bundled config, no mounts:
#   docker run <image>
#
#   # With all data folders and a custom config:
#   docker run \
#     -v $(pwd)/data/trajectories/dataframes:/app/data/trajectories/dataframes \
#     -v $(pwd)/data/networks:/app/data/networks \
#     -v $(pwd)/scenarios:/app/scenarios \
#     -v $(pwd)/runs:/app/runs \
#     -v $(pwd)/my_config.py:/config/config.py \
#     <image>
#
#   # Run IRL_main.py instead:
#   docker run ... <image> src/irl/IRL_main.py
ENTRYPOINT ["/usr/bin/tini", "--", "docker-entrypoint.sh"]
CMD []
