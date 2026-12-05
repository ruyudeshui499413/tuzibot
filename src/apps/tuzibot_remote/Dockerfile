FROM python:3.10-slim
WORKDIR /app
COPY tuzibot_remote/ tuzibot_remote/
ENV TUZIBOT_LISTEN=0.0.0.0 PORT=8080 PYTHONUNBUFFERED=1
USER 65534
EXPOSE 8080
CMD ["python", "-m", "tuzibot_remote.relay"]
