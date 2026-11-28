# BIOBUZZ web sim: FastAPI + MuJoCo (headless physics; rendering happens in the browser).
FROM python:3.11-slim
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 PORT=8080
WORKDIR /app
COPY requirements-web.txt .
RUN pip install --no-cache-dir -r requirements-web.txt
COPY frc_sim/ frc_sim/
COPY sim/ sim/
COPY web/ web/
RUN useradd --create-home --uid 10001 sim && chown -R sim /app/sim
USER sim
EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=3s CMD python -c "import urllib.request;urllib.request.urlopen('http://127.0.0.1:8080/healthz')"
CMD ["python", "web/server.py"]
