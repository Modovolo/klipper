FROM alpine:3.20

WORKDIR /app
COPY . /app

CMD ["sh", "-c", "sleep infinity"]
