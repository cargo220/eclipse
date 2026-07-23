FROM eclipse-v2:humble

USER root

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-humble-joy \
        ros-humble-usb-cam \
    && rm -rf /var/lib/apt/lists/*

COPY docker/ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
