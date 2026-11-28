//! drone_peer: one per drone in the search and rescue simulation.
//!
//! A full member of the same Vertex committee as the ground robots, which
//! sit behind tessera's `vertex_node`. This binary is how a drone gets
//! there without tessera: it links `tashi-vertex` directly. There is no
//! rclrs here, no DDS and no message package. The two tiers share the engine
//! protocol version and the record schema, and nothing else.
//!
//! It decides nothing. The drone's own process starts it, writes the records
//! it wants proposed to this program's standard input, one per line, and
//! reads the ordered log back from its standard output:
//!
//!   READY                 the engine has started
//!   T <payload>           one transaction of the event being delivered
//!   E <count>             the end of an event that carried <count> of them
//!
//! A record is a line of compact JSON and goes into the transaction byte for
//! byte, so it must not contain a newline. Every event is reported, with or
//! without transactions, so the drone can count events exactly as the ground
//! tier does.
//!
//! ## Why two tasks and not one `select!`
//!
//! `recv_message()` is not cancellation-safe: its future registers a pointer
//! to itself with the C library on first poll, so dropping it mid-flight
//! leaves the library writing into freed memory. So the recv loop is a task
//! of its own that is never cancelled, and the input loop is another. The
//! handles are `!Send`, hence a current-thread runtime and a `LocalSet`.
//!
//! Usage:
//!   drone_peer --id a1 --bind 127.0.0.1:47641 --key-file <path> \
//!              --peer <base58-public>@127.0.0.1:47642 [--peer ...]

use std::io::Write as _;
use std::rc::Rc;

use tashi_vertex::{Context, Engine, KeyPublic, KeySecret, Message, Options, Peers, Socket,
                   Transaction};
use tokio::io::{AsyncBufReadExt, BufReader};

struct Args {
    id: String,
    bind: String,
    key: KeySecret,
    peers: Vec<(String, KeyPublic)>,
}

fn usage() -> ! {
    eprintln!(
        "usage: drone_peer --id <name> --bind <addr:port> --key-file <path> \\\n\
         \x20          --peer <b58public>@<addr:port> [--peer ...]"
    );
    std::process::exit(2);
}

fn parse_args() -> Args {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let (mut id, mut bind, mut key_file) = (None, None, None);
    let mut peers = Vec::new();
    let mut i = 0;
    while i < argv.len() {
        let need = |i: usize| -> String { argv.get(i + 1).cloned().unwrap_or_else(|| usage()) };
        match argv[i].as_str() {
            "--id" => id = Some(need(i)),
            "--bind" => bind = Some(need(i)),
            "--key-file" => key_file = Some(need(i)),
            "--peer" => {
                let spec = need(i);
                let Some((pub_b58, addr)) = spec.split_once('@') else { usage() };
                let public: KeyPublic = pub_b58.parse().unwrap_or_else(|e| {
                    eprintln!("drone_peer: bad peer public key: {e:?}");
                    std::process::exit(2);
                });
                peers.push((addr.to_string(), public));
            }
            other => {
                eprintln!("drone_peer: unknown argument {other}");
                usage();
            }
        }
        i += 2;
    }
    // The secret comes from a file, not the command line, where any process
    // on the machine could read it.
    let path = key_file.unwrap_or_else(|| usage());
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| {
        eprintln!("drone_peer: cannot read the key file: {e}");
        std::process::exit(2);
    });
    let key: KeySecret = text.trim().parse().unwrap_or_else(|e| {
        eprintln!("drone_peer: bad secret key: {e:?}");
        std::process::exit(2);
    });
    Args {
        id: id.unwrap_or_else(|| usage()),
        bind: bind.unwrap_or_else(|| usage()),
        key,
        peers,
    }
}

/// Write whole lines to standard output and push them out at once: the drone
/// acts on each event as it lands.
fn say(lines: &str) {
    let out = std::io::stdout();
    let mut out = out.lock();
    if out.write_all(lines.as_bytes()).and_then(|_| out.flush()).is_err() {
        // The drone's process is gone. There is nobody left to serve.
        std::process::exit(0);
    }
}

/// The recv loop. Awaits `recv_message()` in a plain loop and is never
/// cancelled.
async fn recv_loop(me: String, engine: Rc<Engine>) {
    loop {
        match engine.recv_message().await {
            Ok(Some(Message::Event(ev))) => {
                let mut text = String::new();
                let mut count = 0;
                for payload in ev.transactions() {
                    // A payload that is not one line of text is not a record
                    // of ours. It still counts, so every peer numbers the
                    // event's transactions alike.
                    count += 1;
                    if let Ok(line) = std::str::from_utf8(payload) {
                        if !line.contains('\n') {
                            text.push_str("T ");
                            text.push_str(line);
                            text.push('\n');
                        }
                    }
                }
                text.push_str(&format!("E {count}\n"));
                say(&text);
            }
            Ok(Some(Message::SyncPoint(_))) => {}
            Ok(None) => {
                eprintln!("[{me}] event stream closed");
                std::process::exit(1);
            }
            Err(e) => {
                eprintln!("[{me}] recv_message: {e:?}");
                std::process::exit(1);
            }
        }
    }
}

/// The input loop: every line the drone writes is proposed as it stands.
async fn input_loop(me: String, engine: Rc<Engine>) {
    let mut lines = BufReader::new(tokio::io::stdin()).lines();
    loop {
        match lines.next_line().await {
            Ok(Some(line)) => {
                if line.is_empty() {
                    continue;
                }
                let bytes = line.into_bytes();
                let mut tx = Transaction::allocate(bytes.len());
                tx.copy_from_slice(&bytes);
                if let Err(e) = engine.send_transaction(tx) {
                    eprintln!("[{me}] send_transaction failed: {e:?}");
                }
            }
            // The drone closed its end, or is gone: leave the committee.
            Ok(None) | Err(_) => std::process::exit(0),
        }
    }
}

#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = parse_args();
    let me = args.id.clone();

    let mut peers = Peers::with_capacity(args.peers.len() + 1)?;
    for (addr, public) in &args.peers {
        peers.insert(addr, public, Default::default())?;
    }
    peers.insert(&args.bind, &args.key.public(), Default::default())?;

    let context = Context::new()?;
    let socket = Socket::bind(&context, &args.bind).await?;
    let mut options = Options::default();
    // The same cadence the launch file gives every vertex_node, so the whole
    // mesh gossips alike.
    options.set_heartbeat_us(50_000);
    let engine = Rc::new(Engine::start(&context, socket, options, &args.key, peers, false)?);
    eprintln!("[{me}] joined the committee on {} with {} peers", args.bind, args.peers.len());
    say("READY\n");

    let local = tokio::task::LocalSet::new();
    local.spawn_local(recv_loop(me.clone(), Rc::clone(&engine)));
    local.run_until(input_loop(me, engine)).await;
    Ok(())
}
