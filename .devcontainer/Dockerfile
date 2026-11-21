# 来源：基于 radar-et3:noetic，增加 VS Code 的容器用户。
FROM radar-et3:noetic
# 和运行容器相同的编译器/依赖；给 VS Code Server 单独的可写用户目录。
RUN groupadd --gid 1000 vscode \
    && useradd --uid 1000 --gid vscode --create-home --shell /bin/bash vscode \
    && printf '\nsource /opt/ros/noetic/setup.bash\nsource /opt/radar_ws/devel/setup.bash\nif [ -f /work/et3_ws/devel/setup.bash ]; then source /work/et3_ws/devel/setup.bash; fi\n' >> /home/vscode/.bashrc
