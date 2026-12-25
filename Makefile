
NOMAN=	yes

PROG=	btspk
SRCS=	main.c state.c util.c usb.c hci_l2cap.c intel.c avdtp.c audio.c

LDADD+=	-L/usr/local/lib -lsbc -lsndio -lpthread

CFLAGS+=	-Wall -Wextra -Wstrict-prototypes -Wmissing-prototypes -I/usr/local/include

.include <bsd.prog.mk>
