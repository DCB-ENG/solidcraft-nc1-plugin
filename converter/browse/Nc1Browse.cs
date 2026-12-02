// Windows file selection for the installed, unmodified SolidCraft desktop app.
// Opens a populated plugin form for confirmation in SolidCraft.
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Text.RegularExpressions;
using System.Web.Script.Serialization;
using System.Windows.Forms;

namespace SolidCraftNc1Browse {
    public static class Handoff {
        public static readonly UTF8Encoding Utf8 = new UTF8Encoding(false, true);
        public static Dictionary<string, object> Map(params object[] pairs) {
            var result = new Dictionary<string, object>();
            for (int i=0; i<pairs.Length; i+=2) result.Add((string)pairs[i], pairs[i+1]);
            return result;
        }
        public static JavaScriptSerializer Json() {
            return new JavaScriptSerializer { MaxJsonLength=2097152, RecursionLimit=32 };
        }
        public static Dictionary<string, object> ReadFile(string path) {
            if (!String.Equals(Path.GetExtension(path), ".nc1", StringComparison.OrdinalIgnoreCase)) throw new Exception("Choose an .nc1 file.");
            var info = new FileInfo(path);
            if (!info.Exists || info.Length>131072) throw new Exception("Choose an existing NC1 file up to 128 KiB.");
            // Bound the read as well: a changing file must not grow past the cap.
            byte[] bytes;
            using (var input=File.OpenRead(path)) {
                using (var buffer=new MemoryStream()) {
                    var chunk=new byte[8192]; int count;
                    while ((count=input.Read(chunk,0,chunk.Length))>0) {
                        if (buffer.Length+count>131072) throw new Exception("Browse NC1 supports files up to 128 KiB.");
                        buffer.Write(chunk,0,count);
                    }
                    bytes=buffer.ToArray();
                }
            }
            string name=Path.GetFileName(path);
            if (name.Length>240) throw new Exception("Use an NC1 filename of at most 240 characters.");
            string text=Utf8.GetString(bytes);
            return Map("file",name,"selected_file",Map("name",name,"text",text));
        }
        public static object Send(int port, string token, string method, Dictionary<string,object> options) {
            using (var client=new TcpClient()) {
                var pending=client.BeginConnect("127.0.0.1",port,null,null);
                using (pending.AsyncWaitHandle) {
                    if (!pending.AsyncWaitHandle.WaitOne(3000)) throw new Exception("SolidCraft did not answer. Open it and try again.");
                    client.EndConnect(pending);
                }
                client.ReceiveTimeout=15000;client.SendTimeout=15000;
                var stream=client.GetStream();
                byte[] bytes=Utf8.GetBytes(Json().Serialize(Map("id",1,"method",method,"params",options,"token",token))+"\n");
                if (bytes.Length>1048576) throw new Exception("The selected NC1 is too large for the SolidCraft form.");
                stream.Write(bytes,0,bytes.Length);
                var reader=new StreamReader(stream,Utf8);var line=new StringBuilder();
                for (;;) {
                    int c=reader.Read();
                    if (c<0) throw new Exception("SolidCraft closed the connection. Check its window before trying again.");
                    if (c==10) break;
                    if (line.Length>=2097152) throw new Exception("SolidCraft returned an oversized reply.");
                    line.Append((char)c);
                }
                var reply=Json().DeserializeObject(line.ToString()) as Dictionary<string,object>;
                if (reply==null || !reply.ContainsKey("ok")) throw new Exception("SolidCraft returned an invalid reply.");
                if (!Object.Equals(reply["ok"],true)) throw new Exception(reply.ContainsKey("error") ? Convert.ToString(reply["error"]) : "SolidCraft refused the request.");
                return reply.ContainsKey("result") ? reply["result"] : null;
            }
        }
        public static object OpenForm(int port,string token,Dictionary<string,object> selection) {
            // Never retry after a lost response, and never execute a model edit.
            return Send(port,token,"ui.start",Map("command","plugin.edit","params",Map("plugin","solidcraft-dstv","entry","import-nc1","params",selection)));
        }
        public static Endpoint Discover() {
            string folder=Environment.GetEnvironmentVariable("SOLIDCRAFT_CONTROL_DIR");
            if (String.IsNullOrEmpty(folder)) folder=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),"SolidCraft","control");
            string portPath=Path.Combine(folder,"current.port");
            if (!File.Exists(portPath)) throw new Exception("Open SolidCraft before using Browse NC1. If it is already open, check the control connection setting in Preferences > Assistant and restart SolidCraft.");
            string portText=File.ReadAllText(portPath).Trim(); int port;
            if (!Int32.TryParse(portText,out port) || port<1024 || port>65535) throw new Exception("SolidCraft has no valid local connection. Open it and try again.");
            int processId;
            if (!Int32.TryParse(File.ReadAllText(Path.Combine(folder,port+".pid")).Trim(),out processId)) throw new Exception("The SolidCraft connection is stale. Reopen SolidCraft.");
            using (var process=Process.GetProcessById(processId)) {
                if (!String.Equals(process.ProcessName,"solidcraft",StringComparison.OrdinalIgnoreCase)) throw new Exception("The recorded process is not SolidCraft. Reopen SolidCraft.");
            }
            string tokenPath=Path.Combine(folder,port+".token");
            if (new FileInfo(tokenPath).Length>4096) throw new Exception("The SolidCraft connection token is invalid.");
            string token=File.ReadAllText(tokenPath).Trim();
            if (!Regex.IsMatch(token,"\\A[a-fA-F0-9]{32,4096}\\z")) throw new Exception("The SolidCraft connection token is invalid.");
            return new Endpoint { Port=port,Token=token };
        }
        internal static bool SupportsBrowse(string version) {
            if (String.IsNullOrEmpty(version)) return false;
            int suffix = version.IndexOfAny(new[] { '-', '+' });
            string core = suffix < 0 ? version : version.Substring(0, suffix);
            Version parsed;
            if (!Version.TryParse(core, out parsed)) return false;
            var minimum = new Version(0, 3, 3);
            bool prerelease = suffix >= 0 && version[suffix] == '-';
            return parsed > minimum || (parsed == minimum && !prerelease);
        }
        public static void CheckPlugin(Endpoint endpoint) {
            var inventory=Send(endpoint.Port,endpoint.Token,"engine.execute",Map("command","plugin.list","params",Map())) as Dictionary<string,object>;
            if (inventory!=null && inventory.ContainsKey("plugins")) {
                foreach (var item in (IEnumerable)inventory["plugins"]) {
                    var plugin=item as Dictionary<string,object>;
                    if (plugin==null || !plugin.ContainsKey("manifest")) continue;
                    var manifest=plugin["manifest"] as Dictionary<string,object>;
                    object version;
                    if (manifest!=null && Object.Equals(manifest["id"],"solidcraft-dstv")
                        && manifest.TryGetValue("version", out version) && SupportsBrowse(version as string)) return;
                }
            }
            throw new Exception("Install Steel NC1 Converter v0.3.3 or newer before browsing for an NC1 file.");
        }
    }
    public sealed class Endpoint { public int Port; public string Token; }
    internal static class Program {
        [STAThread]
        private static void Main() {
            Application.EnableVisualStyles();Application.SetCompatibleTextRenderingDefault(false);
            try {
                Endpoint endpoint=Handoff.Discover();Handoff.CheckPlugin(endpoint);
                Dictionary<string,object> selection;
                using (var picker=new OpenFileDialog()) {
                    picker.Title="Browse NC1 - Import as Part in SolidCraft";
                    picker.Filter="NC1 files (*.nc1)|*.nc1";picker.CheckFileExists=true;picker.Multiselect=false;picker.RestoreDirectory=true;
                    picker.InitialDirectory=Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments);
                    if (picker.ShowDialog()!=DialogResult.OK) return;
                    selection=Handoff.ReadFile(picker.FileName);
                }
                Handoff.OpenForm(endpoint.Port,endpoint.Token,selection);
                MessageBox.Show("The selected NC1 is ready in SolidCraft. Review the filename and click Apply (Run in older versions) to import it.","Browse NC1",MessageBoxButtons.OK,MessageBoxIcon.Information);
            } catch (Exception error) {
                // No request or authentication token is written to logs or files.
                MessageBox.Show(error.Message,"Browse NC1",MessageBoxButtons.OK,MessageBoxIcon.Error);
            }
        }
    }
}
