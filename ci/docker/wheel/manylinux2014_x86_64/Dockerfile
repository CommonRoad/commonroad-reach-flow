FROM quay.io/pypa/manylinux2014_x86_64

RUN yum update -y && \
    yum install -y wget tar && \
    yum clean all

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
