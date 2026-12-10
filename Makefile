# SPDX-License-Identifier: GPL-2.0-or-later
VERSION = 1.0.0

PREFIX ?= /usr
SBINDIR ?= $(PREFIX)/sbin
DATADIR ?= $(PREFIX)/share/ccci-speech
UNITDIR ?= $(PREFIX)/lib/systemd/system
PARAMS_FILE ?= /etc/ccci-speech/parameters.bin
PYTHON ?= python3

CFLAGS ?= -O2 -g
CFLAGS += -Wall -Wextra
CPPFLAGS += -DPARAMS_FILE='"$(PARAMS_FILE)"' -DEXAMPLE_FILE='"$(DATADIR)/parameters-example.bin"'

SRC = src/ccci-speech.c src/speech-params.c

all: ccci-speech parameters-example.bin

ccci-speech: $(SRC) src/speech-params.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ $(SRC) $(LDFLAGS)

parameters-example.bin: data/parameters-example.txt tools/ccci-speech-params.py
	$(PYTHON) -I tools/ccci-speech-params.py data/parameters-example.txt $@

check: ccci-speech
	$(PYTHON) -I tests/test-params.py --prog ./ccci-speech

install: all
	install -D -m 755 ccci-speech $(DESTDIR)$(SBINDIR)/ccci-speech
	install -D -m 644 parameters-example.bin $(DESTDIR)$(DATADIR)/parameters-example.bin
	install -D -m 644 systemd/ccci-speech.service $(DESTDIR)$(UNITDIR)/ccci-speech.service

clean:
	rm -f ccci-speech parameters-example.bin

.PHONY: all check install clean
