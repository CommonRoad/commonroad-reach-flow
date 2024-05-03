FROM quay.io/pypa/musllinux_1_1_x86_64

RUN apk update && \
    # eigen3 is a header only library, so we can install it here instead of always pulling it during the build
    apk add eigen-dev

WORKDIR /spot

RUN wget http://www.lrde.epita.fr/dload/spot/spot-2.11.6.tar.gz && \
    tar -xvzf spot-2.11.6.tar.gz && \
    cd spot-2.11.6 && \
    # only build static library with position independent code
    ./configure --disable-shared --with-pic && \
    make -j$(nproc) && \
    make install && \
    cd / && \
    rm -rf spot

WORKDIR /build
