"""
Real-time Serial Data Plotter for MIPI Robot
Reads serial data with [PIDLOG] and [SYSMON] keywords and plots in real-time
Suitable for paper reports and analysis
"""

import tkinter as tk
from tkinter import ttk, scrolledtext
import serial
import serial.tools.list_ports
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.animation import FuncAnimation
import re
from collections import deque
import threading
import time


class SerialPlotter:
    def __init__(self, root):
        self.root = root
        self.root.title("MIPI Robot - Serial Data Plotter")
        self.root.geometry("1400x900")
        
        # Serial connection
        self.ser = None
        self.serial_thread = None
        self.running = False
        
        # Data buffers (keep last 10 seconds of data)
        self.max_history_seconds = 10.0
        self.time_data = []
        self.error_left_data = []
        self.error_right_data = []
        self.error_balance_data = []
        self.output_l_data = []
        self.output_r_data = []
        self.ram_time_data = []
        self.ram_used_pct = []
        self.ram_free_pct = []
        self.ram_total_kb = 0
        self.cpu_usage_data = []
        
        self.start_time = time.time()
        
        # Create GUI
        self._create_gui()
        
        # Animation
        self.ani_pid = None
        self.ani_output = None
        self.ani_mem = None
        
    def _create_gui(self):
        # Control panel
        control_frame = ttk.LabelFrame(self.root, text="Serial Connection", padding=10)
        control_frame.pack(fill=tk.X, padx=10, pady=5)
        
        # Port selection
        ttk.Label(control_frame, text="Port:").grid(row=0, column=0, padx=5)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(control_frame, textvariable=self.port_var, width=20)
        self.port_combo['values'] = self._get_serial_ports()
        if self.port_combo['values']:
            self.port_combo.current(0)
        self.port_combo.grid(row=0, column=1, padx=5)
        
        # Baud rate
        ttk.Label(control_frame, text="Baud:").grid(row=0, column=2, padx=5)
        self.baud_var = tk.StringVar(value="115200")
        baud_entry = ttk.Entry(control_frame, textvariable=self.baud_var, width=10)
        baud_entry.grid(row=0, column=3, padx=5)
        
        # Buttons
        self.connect_btn = ttk.Button(control_frame, text="Connect", command=self._toggle_connection)
        self.connect_btn.grid(row=0, column=4, padx=5)
        
        refresh_btn = ttk.Button(control_frame, text="Refresh Ports", command=self._refresh_ports)
        refresh_btn.grid(row=0, column=5, padx=5)
        
        clear_btn = ttk.Button(control_frame, text="Clear Data", command=self._clear_data)
        clear_btn.grid(row=0, column=6, padx=5)
        
        export_btn = ttk.Button(control_frame, text="Export PNG", command=self._export_plot)
        export_btn.grid(row=0, column=7, padx=5)
        
        # Status
        self.status_var = tk.StringVar(value="Disconnected")
        status_label = ttk.Label(control_frame, textvariable=self.status_var, foreground="red")
        status_label.grid(row=0, column=8, padx=10)
        
        # Create notebook for tabs
        notebook = ttk.Notebook(self.root)
        notebook.pack(fill=tk.BOTH, expand=True, padx=10, pady=5)
        
        # PID Error tab
        pid_frame = ttk.Frame(notebook)
        notebook.add(pid_frame, text="PID Errors")
        self._create_pid_plot(pid_frame)
        
        # Output tab
        output_frame = ttk.Frame(notebook)
        notebook.add(output_frame, text="Motor Outputs")
        self._create_output_plot(output_frame)
        
        # Memory tab
        mem_frame = ttk.Frame(notebook)
        notebook.add(mem_frame, text="System Memory")
        self._create_memory_plot(mem_frame)
        
        # Raw log tab
        log_frame = ttk.Frame(notebook)
        notebook.add(log_frame, text="Raw Serial Log")
        self._create_log_view(log_frame)
        
    def _create_pid_plot(self, parent):
        self.pid_fig, self.pid_axes = plt.subplots(3, 1, figsize=(12, 8))
        self.pid_fig.tight_layout(pad=3.0)
        
        # Error left/right
        self.pid_axes[0].set_title("Position Errors (Left & Right)")
        self.pid_axes[0].set_ylabel("Error (rad)")
        self.pid_axes[0].grid(True, alpha=0.3)
        self.line_error_left, = self.pid_axes[0].plot([], [], 'b-', label='Error Left', linewidth=1.5)
        self.line_error_right, = self.pid_axes[0].plot([], [], 'r-', label='Error Right', linewidth=1.5)
        self.pid_axes[0].legend(loc='upper right')
        
        # Balance error
        self.pid_axes[1].set_title("Balance Error (Pitch)")
        self.pid_axes[1].set_ylabel("Error (rad)")
        self.pid_axes[1].grid(True, alpha=0.3)
        self.line_error_balance, = self.pid_axes[1].plot([], [], 'g-', label='Error Balance', linewidth=1.5)
        self.pid_axes[1].legend(loc='upper right')
        
        # Combined view
        self.pid_axes[2].set_title("All Errors Combined")
        self.pid_axes[2].set_xlabel("Time (s)")
        self.pid_axes[2].set_ylabel("Error (rad)")
        self.pid_axes[2].grid(True, alpha=0.3)
        self.line_combined_left, = self.pid_axes[2].plot([], [], 'b-', alpha=0.6, label='Left')
        self.line_combined_right, = self.pid_axes[2].plot([], [], 'r-', alpha=0.6, label='Right')
        self.line_combined_balance, = self.pid_axes[2].plot([], [], 'g-', alpha=0.6, label='Balance')
        self.pid_axes[2].legend(loc='upper right')
        
        canvas = FigureCanvasTkAgg(self.pid_fig, parent)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
    def _create_output_plot(self, parent):
        self.output_fig, self.output_ax = plt.subplots(1, 1, figsize=(12, 6))
        self.output_fig.tight_layout(pad=3.0)
        
        self.output_ax.set_title("Motor Control Outputs")
        self.output_ax.set_xlabel("Time (s)")
        self.output_ax.set_ylabel("Output")
        self.output_ax.grid(True, alpha=0.3)
        
        self.line_output_l, = self.output_ax.plot([], [], 'b-', label='Output Left', linewidth=1.5)
        self.line_output_r, = self.output_ax.plot([], [], 'r-', label='Output Right', linewidth=1.5)
        self.output_ax.legend(loc='upper right')
        
        canvas = FigureCanvasTkAgg(self.output_fig, parent)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
    def _create_memory_plot(self, parent):
        self.mem_fig, (self.mem_ax, self.cpu_ax) = plt.subplots(2, 1, figsize=(12, 8))
        self.mem_fig.tight_layout(pad=3.0)
        
        # Memory plot
        self.mem_ax.set_title("System Memory Usage")
        self.mem_ax.set_ylabel("Memory (%)")
        self.mem_ax.grid(True, alpha=0.3)
        self.mem_ax.set_ylim(0, 100)
        
        self.line_ram_used, = self.mem_ax.plot([], [], 'r-', label='RAM Used %', linewidth=1.5)
        self.line_ram_free, = self.mem_ax.plot([], [], 'g-', label='RAM Free %', linewidth=1.5)
        self.mem_ax.legend(loc='upper right')
        
        # Add text annotation for total RAM (will update dynamically)
        self.mem_text = self.mem_ax.text(0.02, 0.98, '', transform=self.mem_ax.transAxes,
                                         verticalalignment='top', fontsize=10,
                                         bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
        
        # CPU plot
        self.cpu_ax.set_title("CPU Usage")
        self.cpu_ax.set_xlabel("Time (s)")
        self.cpu_ax.set_ylabel("CPU (%)")
        self.cpu_ax.grid(True, alpha=0.3)
        self.cpu_ax.set_ylim(0, 100)
        
        self.line_cpu, = self.cpu_ax.plot([], [], 'b-', label='CPU Usage', linewidth=1.5)
        self.cpu_ax.legend(loc='upper right')
        
        canvas = FigureCanvasTkAgg(self.mem_fig, parent)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
    def _create_log_view(self, parent):
        self.log_text = scrolledtext.ScrolledText(parent, wrap=tk.WORD, height=30)
        self.log_text.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        
    def _get_serial_ports(self):
        ports = serial.tools.list_ports.comports()
        return [port.device for port in ports]
    
    def _refresh_ports(self):
        self.port_combo['values'] = self._get_serial_ports()
        if self.port_combo['values']:
            self.port_combo.current(0)
    
    def _toggle_connection(self):
        if not self.running:
            self._connect()
        else:
            self._disconnect()
    
    def _connect(self):
        try:
            port = self.port_var.get()
            baud = int(self.baud_var.get())
            
            self.ser = serial.Serial(port, baud, timeout=0.1, write_timeout=0.1)
            try:
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
            except Exception:
                pass
            self.running = True
            
            # Start serial reading thread
            self.serial_thread = threading.Thread(target=self._read_serial, daemon=True)
            self.serial_thread.start()
            
            # Start animation for all figures
            self.ani_pid = FuncAnimation(self.pid_fig, self._update_plots, interval=100, blit=False, cache_frame_data=False)
            self.ani_output = FuncAnimation(self.output_fig, self._update_plots, interval=100, blit=False, cache_frame_data=False)
            self.ani_mem = FuncAnimation(self.mem_fig, self._update_plots, interval=100, blit=False, cache_frame_data=False)
            
            self.status_var.set(f"Connected to {port} @ {baud}")
            self.connect_btn.config(text="Disconnect")
            
            # Update log
            self._log(f"Connected to {port} at {baud} baud\n")
            
        except Exception as e:
            self._log(f"Connection error: {e}\n")
            self.status_var.set(f"Error: {e}")
    
    def _disconnect(self):
        self.running = False
        
        if self.serial_thread:
            self.serial_thread.join(timeout=1)
        
        if self.ser and self.ser.is_open:
            self.ser.close()
        
        if self.ani_pid:
            self.ani_pid.event_source.stop()
        if self.ani_output:
            self.ani_output.event_source.stop()
        if self.ani_mem:
            self.ani_mem.event_source.stop()
        
        self.status_var.set("Disconnected")
        self.connect_btn.config(text="Connect")
        self._log("Disconnected\n")
    
    def _read_serial(self):
        """Background thread to read serial data"""
        while self.running:
            try:
                if self.ser and self.ser.is_open:
                    line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        self._parse_line(line)
            except (PermissionError, OSError) as e:
                self._log(f"Read error: {e}\n")
                self.root.after(0, self._disconnect)
                break
            except Exception as e:
                self._log(f"Read error: {e}\n")
                time.sleep(0.1)
    
    def _parse_line(self, line):
        """Parse incoming serial line"""
        # Log to raw view (throttle to avoid GUI lag)
        if len(line) < 500:  # Avoid logging extremely long lines
            self._log(line + '\n')
        
        current_time = time.time() - self.start_time
        
        # Parse PIDLOG (allow ESP-IDF prefix before [PIDLOG])
        pidlog_match = re.search(
            r'.*\[PIDLOG\]\s+error_left:\s*([-\d.]+),\s*error_right:\s*([-\d.]+),\s*error_balance:\s*([-\d.]+),\s*output_l:\s*([-\d.]+),\s*output_r:\s*([-\d.]+)',
            line
        )
        if pidlog_match:
            self.time_data.append(current_time)
            self.error_left_data.append(float(pidlog_match.group(1)))
            self.error_right_data.append(float(pidlog_match.group(2)))
            self.error_balance_data.append(float(pidlog_match.group(3)))
            self.output_l_data.append(float(pidlog_match.group(4)))
            self.output_r_data.append(float(pidlog_match.group(5)))
            self._trim_old_data()
            return
        
        # Parse SYSMON (new format with percentages and CPU)
        # [SYSMON] RAM_Used: X%, RAM_Free: Y%, RAM_Total: Z KB, CPU_Usage: W%
        sysmon_match = re.search(
            r'.*\[SYSMON\]\s+RAM_Used:\s*([\d.]+)%,\s*RAM_Free:\s*([\d.]+)%,\s*RAM_Total:\s*(\d+)\s*KB,\s*CPU_Usage:\s*([\d.]+)%',
            line
        )
        if sysmon_match:
            ram_used_pct = float(sysmon_match.group(1))
            ram_free_pct = float(sysmon_match.group(2))
            ram_total_kb = int(sysmon_match.group(3))
            cpu_usage = float(sysmon_match.group(4))
            
            self.ram_time_data.append(current_time)
            self.ram_used_pct.append(ram_used_pct)
            self.ram_free_pct.append(ram_free_pct)
            self.ram_total_kb = ram_total_kb
            self.cpu_usage_data.append(cpu_usage)
            
            print(f"Parsed SYSMON: t={current_time:.2f}, RAM_Used={ram_used_pct:.1f}%, CPU={cpu_usage:.1f}%, Total={ram_total_kb}KB")
            self._trim_old_data()
    
    def _trim_old_data(self):
        """Remove data older than max_history_seconds"""
        current_time = time.time() - self.start_time
        cutoff_time = current_time - self.max_history_seconds
        
        # Trim PID data
        while self.time_data and self.time_data[0] < cutoff_time:
            self.time_data.pop(0)
            self.error_left_data.pop(0)
            self.error_right_data.pop(0)
            self.error_balance_data.pop(0)
            self.output_l_data.pop(0)
            self.output_r_data.pop(0)
        
        # Trim RAM data
        while self.ram_time_data and self.ram_time_data[0] < cutoff_time:
            self.ram_time_data.pop(0)
            self.ram_used_pct.pop(0)
            self.ram_free_pct.pop(0)
            self.cpu_usage_data.pop(0)
    
    def _update_plots(self, frame):
        """Update all plots with new data"""
        has_pid_data = len(self.time_data) > 0
        has_mem_data = len(self.ram_time_data) > 0
        
        if not has_pid_data and not has_mem_data:
            return
        
        # Update PID error plots
        if has_pid_data and len(self.error_left_data) > 0:
            self.line_error_left.set_data(self.time_data, self.error_left_data)
            self.line_error_right.set_data(self.time_data, self.error_right_data)
            self.line_error_balance.set_data(self.time_data, self.error_balance_data)
            self.line_combined_left.set_data(self.time_data, self.error_left_data)
            self.line_combined_right.set_data(self.time_data, self.error_right_data)
            self.line_combined_balance.set_data(self.time_data, self.error_balance_data)
            
            # Auto-scale
            for ax in self.pid_axes:
                ax.relim()
                ax.autoscale_view()
        
        # Update output plots
        if has_pid_data and len(self.output_l_data) > 0:
            self.line_output_l.set_data(self.time_data, self.output_l_data)
            self.line_output_r.set_data(self.time_data, self.output_r_data)
            self.output_ax.relim()
            self.output_ax.autoscale_view()
        
        # Update memory plots
        if has_mem_data and len(self.ram_used_pct) > 0:
            self.line_ram_used.set_data(self.ram_time_data, self.ram_used_pct)
            self.line_ram_free.set_data(self.ram_time_data, self.ram_free_pct)
            self.line_cpu.set_data(self.ram_time_data, self.cpu_usage_data)
            
            # Update memory text annotation
            if self.ram_total_kb > 0:
                avg_used = sum(self.ram_used_pct[-10:]) / min(10, len(self.ram_used_pct))
                self.mem_text.set_text(f'Total RAM: {self.ram_total_kb} KB\nAvg Used: {avg_used:.1f}%')
            
            self.mem_ax.relim()
            self.mem_ax.autoscale_view()
            self.cpu_ax.relim()
            self.cpu_ax.autoscale_view()
            print(f"Updated memory plot: {len(self.ram_time_data)} points, time range [{self.ram_time_data[0]:.2f}, {self.ram_time_data[-1]:.2f}]")
        
        # Redraw all canvases (force immediate update)
        try:
            if has_pid_data:
                self.pid_fig.canvas.draw()
                self.pid_fig.canvas.flush_events()
                self.output_fig.canvas.draw()
                self.output_fig.canvas.flush_events()
            if has_mem_data:
                self.mem_fig.canvas.draw()
                self.mem_fig.canvas.flush_events()
        except Exception as e:
            print(f"Draw error: {e}")
    
    def _clear_data(self):
        """Clear all data buffers and reset plots"""
        # Clear data buffers
        self.time_data.clear()
        self.error_left_data.clear()
        self.error_right_data.clear()
        self.error_balance_data.clear()
        self.output_l_data.clear()
        self.output_r_data.clear()
        self.ram_time_data.clear()
        self.ram_used_pct.clear()
        self.ram_free_pct.clear()
        self.cpu_usage_data.clear()
        self.ram_total_kb = 0
        self.start_time = time.time()
        
        # Reset all plot lines to empty
        self.line_error_left.set_data([], [])
        self.line_error_right.set_data([], [])
        self.line_error_balance.set_data([], [])
        self.line_combined_left.set_data([], [])
        self.line_combined_right.set_data([], [])
        self.line_combined_balance.set_data([], [])
        self.line_output_l.set_data([], [])
        self.line_output_r.set_data([], [])
        self.line_ram_used.set_data([], [])
        self.line_ram_free.set_data([], [])
        self.line_cpu.set_data([], [])
        
        # Reset axis limits
        for ax in self.pid_axes:
            ax.relim()
            ax.autoscale_view()
        self.output_ax.relim()
        self.output_ax.autoscale_view()
        self.mem_ax.relim()
        self.mem_ax.autoscale_view()
        self.cpu_ax.relim()
        self.cpu_ax.autoscale_view()
        
        # Redraw all figures
        try:
            self.pid_fig.canvas.draw()
            self.pid_fig.canvas.flush_events()
            self.output_fig.canvas.draw()
            self.output_fig.canvas.flush_events()
            self.mem_fig.canvas.draw()
            self.mem_fig.canvas.flush_events()
        except Exception:
            pass
        
        self._log("Data cleared and plots reset\n")
    
    def _export_plot(self):
        """Export current plots as PNG"""
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        
        # Save PID plot
        self.pid_fig.savefig(f"pid_errors_{timestamp}.png", dpi=300, bbox_inches='tight')
        
        # Save output plot
        self.output_fig.savefig(f"motor_outputs_{timestamp}.png", dpi=300, bbox_inches='tight')
        
        # Save memory plot
        self.mem_fig.savefig(f"memory_usage_{timestamp}.png", dpi=300, bbox_inches='tight')
        
        self._log(f"Plots exported as PNG (timestamp: {timestamp})\n")
    
    def _log(self, message):
        """Add message to log view"""
        self.log_text.insert(tk.END, message)
        self.log_text.see(tk.END)
    
    def on_close(self):
        """Cleanup on window close"""
        self._disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = SerialPlotter(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
