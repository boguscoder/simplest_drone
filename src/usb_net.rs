//! Link layout:
//!
//! - drone: `192.168.7.1/24`, static, and runs the minimal DHCP server below
//! - phone: `192.168.7.20`, handed out by that server
//!
//! The DHCP "server" answers DISCOVER/REQUEST with the single fixed lease
//! above and always broadcasts its replies: the phone has no IP yet, so a
//! unicast OFFER would need ARP for an address the phone does not answer to.

use crate::{
    cmd,
    telemetry::{PARAM_VALUE_CHANNEL, USB_CHANNEL},
    usb::UsbDriver,
};
use drone_consts::link::{DHCP_LEASE_IP, NCM_HOST_MAC, NCM_MAC, NET_IP, TELE_PORT};
use embassy_futures::select::{Either, select};
use embassy_net::{
    Config, ConfigV4, IpAddress, IpEndpoint, IpListenEndpoint, Ipv4Address, Ipv4Cidr,
    StackResources, StaticConfigV4,
    tcp::TcpSocket,
    udp::{PacketMetadata, UdpSocket},
};
use embassy_rp::clocks::RoscRng;
use embassy_usb::class::cdc_ncm::{
    CdcNcmClass, State as NcmState,
    embassy_net::{Device, Runner, State as NetState},
};
use static_cell::StaticCell;

// Full Ethernet frame: 14-byte header + 1500 IP MTU. The NCM class parser
// copies host datagrams into the channel buffer without bounds-checking
// against it, so a 1500 here panics on the first full-size frame. Same
// value as the upstream embassy usb_ethernet example.
pub const NET_MTU: usize = 1514;
pub const NET_N_RX: usize = 2;
pub const NET_N_TX: usize = 2;
pub const NET_MAX_PACKET_SIZE: u16 = 64;

type NcmRunner<'a> = Runner<'a, UsbDriver, NET_MTU>;
type NcmDevice<'a> = Device<'a, NET_MTU>;

pub fn add_ncm(
    builder: &mut embassy_usb::Builder<'static, UsbDriver>,
) -> (NcmRunner<'static>, NcmDevice<'static>) {
    static NCM_STATE: StaticCell<NcmState<'static>> = StaticCell::new();
    static NET_STATE: StaticCell<NetState<NET_MTU, NET_N_RX, NET_N_TX>> = StaticCell::new();

    let ncm = CdcNcmClass::new(
        builder,
        NCM_STATE.init(NcmState::new()),
        NCM_HOST_MAC,
        NET_MAX_PACKET_SIZE,
    );
    ncm.into_embassy_net_device(NET_STATE.init(NetState::new()), NCM_MAC)
}

pub fn init(
    spawner: embassy_executor::Spawner,
    ncm_runner: NcmRunner<'static>,
    net_device: NcmDevice<'static>,
) {
    let mut net_config = Config::default();
    net_config.ipv4 = ConfigV4::Static(StaticConfigV4 {
        address: Ipv4Cidr::new(
            Ipv4Address::new(NET_IP[0], NET_IP[1], NET_IP[2], NET_IP[3]),
            24,
        ),
        gateway: None,
        dns_servers: Default::default(),
    });

    static NET_RESOURCES: StaticCell<StackResources<4>> = StaticCell::new();
    let mut rng = RoscRng;
    let seed = rng.next_u64();
    let (stack, stack_runner) = embassy_net::new(
        net_device,
        net_config,
        NET_RESOURCES.init(StackResources::new()),
        seed,
    );

    spawner.spawn(ncm_task(ncm_runner).unwrap());
    spawner.spawn(stack_task(stack_runner).unwrap());
    spawner.spawn(dhcp_task(stack).unwrap());
    spawner.spawn(tcp_task(stack).unwrap());
    log::info!(
        "usb-net: NCM gadget up, drone at {}.{}.{}.{}",
        NET_IP[0],
        NET_IP[1],
        NET_IP[2],
        NET_IP[3]
    );
}

const DHCP_SERVER_PORT: u16 = 67;
const DHCP_CLIENT_PORT: u16 = 68;
const DHCP_RX_SIZE: usize = 600;
const DHCP_TX_SIZE: usize = 320;
const DHCP_N_META: usize = 2;
const LEASE_SECONDS: u32 = 300;

const TCP_RX_SIZE: usize = 512;
const TCP_TX_SIZE: usize = 4096;
const CMD_BUF_SIZE: usize = 256;

const TCP_LIVENESS_MS: u64 = 5_000;

#[embassy_executor::task]
pub async fn ncm_task(runner: NcmRunner<'static>) {
    runner.run().await
}

#[embassy_executor::task]
pub async fn stack_task(mut runner: embassy_net::Runner<'static, NcmDevice<'static>>) {
    runner.run().await
}

#[embassy_executor::task]
pub async fn dhcp_task(stack: embassy_net::Stack<'static>) {
    static RX_META: StaticCell<[PacketMetadata; DHCP_N_META]> = StaticCell::new();
    static RX_BUF: StaticCell<[u8; DHCP_RX_SIZE]> = StaticCell::new();
    static TX_META: StaticCell<[PacketMetadata; DHCP_N_META]> = StaticCell::new();
    static TX_BUF: StaticCell<[u8; DHCP_TX_SIZE]> = StaticCell::new();
    static MSG_BUF: StaticCell<[u8; DHCP_RX_SIZE]> = StaticCell::new();
    static REPLY_BUF: StaticCell<[u8; DHCP_TX_SIZE]> = StaticCell::new();

    let mut socket = UdpSocket::new(
        stack,
        RX_META.init([PacketMetadata::EMPTY; DHCP_N_META]),
        RX_BUF.init([0; DHCP_RX_SIZE]),
        TX_META.init([PacketMetadata::EMPTY; DHCP_N_META]),
        TX_BUF.init([0; DHCP_TX_SIZE]),
    );
    if socket
        .bind(IpListenEndpoint {
            addr: None,
            port: DHCP_SERVER_PORT,
        })
        .is_err()
    {
        log::error!("dhcp: bind failed");
        return;
    }
    let msg_buf = MSG_BUF.init([0; DHCP_RX_SIZE]);
    let reply_buf = REPLY_BUF.init([0; DHCP_TX_SIZE]);
    let broadcast = IpEndpoint::new(
        IpAddress::Ipv4(Ipv4Address::new(255, 255, 255, 255)),
        DHCP_CLIENT_PORT,
    );

    loop {
        let (len, _meta) = match socket.recv_from(msg_buf).await {
            Ok(v) => v,
            Err(e) => {
                log::warn!("dhcp: recv err {:?}", e);
                embassy_time::Timer::after_millis(50).await;
                continue;
            }
        };
        let Some(reply_len) = dhcp_reply(&msg_buf[..len], reply_buf) else {
            continue;
        };
        if let Err(e) = socket.send_to(&reply_buf[..reply_len], broadcast).await {
            log::warn!("dhcp: send err {:?}", e);
        }
    }
}

fn dhcp_reply(msg: &[u8], reply: &mut [u8]) -> Option<usize> {
    const BOOTREQUEST: u8 = 1;
    const BOOTREPLY: u8 = 2;
    const MAGIC: [u8; 4] = [0x63, 0x82, 0x53, 0x63];
    const HDR_LEN: usize = 240;

    if msg.len() < HDR_LEN + MAGIC.len()
        || msg[0] != BOOTREQUEST
        || msg[HDR_LEN - 4..HDR_LEN] != MAGIC
    {
        return None;
    }
    let hlen = (msg[2] as usize).min(16);

    let mut msg_type = 0u8;
    // Options begin right after the magic cookie, which HDR_LEN already
    // spans (it ends at the cookie) — not after it.
    let mut i = HDR_LEN;
    while i + 1 < msg.len() {
        match msg[i] {
            0 => i += 1,  // pad
            255 => break, // end
            code => {
                let len = msg[i + 1] as usize;
                if i + 2 + len > msg.len() {
                    break;
                }
                if code == 53 && len >= 1 {
                    msg_type = msg[i + 2];
                }
                i += 2 + len;
            }
        }
    }

    let reply_type = match msg_type {
        1 => 2, // DISCOVER -> OFFER
        3 => 5, // REQUEST   -> ACK
        _ => return None,
    };

    reply.fill(0);
    reply[0] = BOOTREPLY;
    reply[1] = 1; // htype: Ethernet
    reply[2] = 6; // hlen
    reply[4..8].copy_from_slice(&msg[4..8]); // transaction id
    reply[16..20].copy_from_slice(&DHCP_LEASE_IP); // yiaddr: "your" (client) IP
    reply[28..28 + hlen].copy_from_slice(&msg[28..28 + hlen]); // client MAC
    reply[HDR_LEN - 4..HDR_LEN].copy_from_slice(&MAGIC);

    let mut o = HDR_LEN;
    let mut opt = |code: u8, val: &[u8]| {
        reply[o] = code;
        reply[o + 1] = val.len() as u8;
        reply[o + 2..o + 2 + val.len()].copy_from_slice(val);
        o += 2 + val.len();
    };
    opt(53, &[reply_type]); // message type
    opt(50, &DHCP_LEASE_IP); // requested address
    opt(1, &[255, 255, 255, 0]); // subnet mask
    // No option 3 (router): the drone does not forward, and advertising one
    // makes the host install it as the default gateway.
    opt(54, &NET_IP); // server identifier
    opt(51, &LEASE_SECONDS.to_be_bytes()); // lease time
    reply[o] = 255; // end
    Some(o + 1)
}

#[embassy_executor::task]
pub async fn tcp_task(stack: embassy_net::Stack<'static>) {
    static RX_BUF: StaticCell<[u8; TCP_RX_SIZE]> = StaticCell::new();
    static TX_BUF: StaticCell<[u8; TCP_TX_SIZE]> = StaticCell::new();
    static CMD_BUF: StaticCell<[u8; CMD_BUF_SIZE]> = StaticCell::new();

    let mut socket = TcpSocket::new(
        stack,
        RX_BUF.init([0; TCP_RX_SIZE]),
        TX_BUF.init([0; TCP_TX_SIZE]),
    );
    let value_receiver = PARAM_VALUE_CHANNEL.receiver();
    let tele_receiver = USB_CHANNEL.receiver();
    let cmd_buf = CMD_BUF.init([0; CMD_BUF_SIZE]);
    let listen = IpListenEndpoint {
        addr: None,
        port: TELE_PORT,
    };

    loop {
        // `accept` can fail synchronously (e.g. InvalidState); without a
        // delay that is a zero-yield spin that starves every other task.
        if let Err(e) = socket.accept(listen).await {
            log::warn!("tcp: accept err {:?}, retrying", e);
            embassy_time::Timer::after_millis(100).await;
            continue;
        }
        log::info!("tcp: client connected on {}", TELE_PORT);

        let (mut reader, mut writer) = socket.split();
        loop {
            let event = select(
                reader.read(cmd_buf),
                select(
                    async {
                        let frame = select(value_receiver.receive(), tele_receiver.receive()).await;
                        let (frame, len) = match frame {
                            Either::First(value) => (value, 6),
                            Either::Second(tele) => (tele, 2 + (tele[1] & 0x0F) as usize * 4),
                        };
                        // write() may be partial (TX buffer pressure); a dropped
                        // tail desyncs the peer's frame parser for one frame
                        let mut off = 0;
                        while off < len {
                            match writer.write(&frame[off..len]).await {
                                Ok(n) => off += n,
                                Err(_) => return Err(embassy_net::tcp::Error::ConnectionReset),
                            }
                        }
                        Ok(())
                    },
                    embassy_time::Timer::after_millis(TCP_LIVENESS_MS),
                ),
            )
            .await;

            let disconnected = match event {
                Either::First(Ok(n)) if n > 0 => {
                    cmd::process_payload(&cmd_buf[..n]).await;
                    false
                }
                Either::First(_) => true, // EOF or error
                Either::Second(Either::First(Ok(()))) => false,
                Either::Second(Either::First(Err(_))) => true,
                Either::Second(Either::Second(())) => true, // liveness timeout
            };
            if disconnected {
                break;
            }
        }

        // Force the connection closed so the next accept() can re-listen
        // even if the peer vanished without a FIN (e.g. USB unplug).
        socket.abort();
        log::info!("tcp: client gone");
    }
}
