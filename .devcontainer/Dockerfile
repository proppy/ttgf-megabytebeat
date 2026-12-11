ARG VARIANT=ubuntu-24.04
FROM mcr.microsoft.com/vscode/devcontainers/base:${VARIANT}

ENV DEBIAN_FRONTEND=noninteractive
ENV PDK_ROOT=/home/vscode/ttsetup/pdk
ENV PDK=gf180mcuD

RUN apt update
RUN apt install -y iverilog gtkwave python3 python3-pip python3-venv python3-tk python-is-python3 libcairo2 verilator libpng-dev libqhull-dev

# Clone tt-support-tools
RUN mkdir -p /ttsetup
RUN git clone https://github.com/TinyTapeout/tt-support-tools /ttsetup/tt-support-tools

COPY pyproject.toml /ttsetup/pyproject.toml
COPY .devcontainer/copy_tt_support_tools.sh /ttsetup

# Keep repo tools (/ttsetup/venv, activated by devcontainer.json) separate from
# tt-support-tools (/ttsetup/tt-venv): tt-support-tools pins requests==2.32.4,
# klayout<0.30, and numpy<2, whereas pyproject.toml requires kfactory>=2.4.4,<2.5
# (requests>=2.32.5, klayout>=0.30, numpy>=2) and librelane==3.0.17.
RUN python -m venv /ttsetup/venv && \
    python -m venv /ttsetup/tt-venv && \
    /ttsetup/venv/bin/pip install uv && \
    /ttsetup/venv/bin/uv pip install --python /ttsetup/venv/bin/python \
        -r /ttsetup/pyproject.toml && \
    /ttsetup/venv/bin/uv pip install --python /ttsetup/tt-venv/bin/python \
        -r /ttsetup/tt-support-tools/requirements.txt

ENV PATH="/ttsetup/venv/bin:${PATH}"

# Install verible (for formatting)
RUN umask 022 && \
    curl -L https://github.com/chipsalliance/verible/releases/download/v0.0-4023-gc1271a00/verible-v0.0-4023-gc1271a00-linux-static-x86_64.tar.gz | \
    tar zxf - -C /usr/local --strip-components=1 && \
    chmod 755 /usr/local/bin

# LibreLane==3.0.17 is installed in /ttsetup/venv from pyproject.toml above.
# Use /ttsetup/tt-venv/bin/python when running TinyTapeout tt/tt_tool.py.
