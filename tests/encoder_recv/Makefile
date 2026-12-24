CC = gcc
CFLAGS = -std=c11 -Wall -Wextra -Werror -O1
INCLUDES = -Istubs -I../../modules/board_comm -I../../modules/algorithm
SOURCES = test_encoder_recv.c ../../modules/board_comm/encoder_recv.c ../../modules/algorithm/crc8.c
TARGET = test_encoder_recv

.PHONY: test clean

test: $(TARGET)
	./$(TARGET)

$(TARGET): $(SOURCES) ../../modules/board_comm/encoder_recv.h
	$(CC) $(CFLAGS) $(INCLUDES) $(SOURCES) -o $(TARGET) -lm

clean:
	rm -f $(TARGET)
