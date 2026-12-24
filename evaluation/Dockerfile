ARG SIM_IMAGE=sanehal-sim:phase2
FROM ${SIM_IMAGE}
# RViz is measured on a private virtual display, even on a headless PC.
RUN apt-get -o Dir::Etc::sourcelist=/etc/apt/sources.list.d/ubuntu.sources \
      -o Dir::Etc::sourceparts=- update \
    && apt-get install -y --no-install-recommends xvfb python3-scipy \
    && rm -rf /var/lib/apt/lists/*
