package hu.viktornagy.scout

import com.jcraft.jsch.ChannelExec
import com.jcraft.jsch.JSch
import java.io.ByteArrayOutputStream

/** Runs one command on the robot over SSH. Blocking: call off the main thread. */
object RobotShell {
    fun run(ip: String, user: String, password: String, command: String, timeoutMs: Long = 20_000): String {
        val session = JSch().getSession(user.ifBlank { "root" }, ip, 22)
        session.setPassword(password)
        session.setConfig("PreferredAuthentications", "password,keyboard-interactive")
        session.setConfig("StrictHostKeyChecking", "no")
        // the robot runs an old SSH server: allow its older algorithms too
        session.setConfig("server_host_key", session.getConfig("server_host_key") + ",ssh-rsa")
        session.setConfig("PubkeyAcceptedAlgorithms", session.getConfig("PubkeyAcceptedAlgorithms") + ",ssh-rsa")
        session.setConfig("kex", session.getConfig("kex") + ",diffie-hellman-group14-sha1,diffie-hellman-group1-sha1")
        session.connect(8000)
        try {
            val ch = session.openChannel("exec") as ChannelExec
            ch.setCommand(command)
            val err = ByteArrayOutputStream()
            ch.setErrStream(err)
            val input = ch.inputStream
            ch.connect(5000)
            val out = ByteArrayOutputStream()
            val buf = ByteArray(8192)
            val end = System.currentTimeMillis() + timeoutMs
            while (System.currentTimeMillis() < end && out.size() < 200_000) {
                while (input.available() > 0) {
                    val n = input.read(buf)
                    if (n < 0) break
                    out.write(buf, 0, n)
                }
                if (ch.isClosed && input.available() == 0) break
                Thread.sleep(50)
            }
            val code = ch.exitStatus
            ch.disconnect()
            val text = out.toString("UTF-8") + err.toString("UTF-8")
            return if (code > 0) "$text\n[exit code $code]" else text
        } finally {
            session.disconnect()
        }
    }
}
