FROM robotis/physical-ai-server@sha256:fd1a79000ed34428426183d91cc018c2d38869d4ea4eac4879a3634716e5309d
# The image installs LeRobot under /root. Allow traversal for the GPU host user's UID.
RUN chmod 0711 /root
WORKDIR /work
ENV HOME=/cache HF_HOME=/cache/huggingface TORCH_HOME=/cache/torch \
    HF_HUB_OFFLINE=1 HF_DATASETS_OFFLINE=1 PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
COPY check.py /work/check.py
ENTRYPOINT ["python3"]
CMD ["/work/check.py", "--device", "cuda"]
