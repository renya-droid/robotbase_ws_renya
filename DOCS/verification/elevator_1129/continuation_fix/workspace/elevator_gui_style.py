"""Shared visual styling only; no launch or settings behavior."""
STYLE = '''
QWidget { font-size: 14px; color: #243449; }
QMainWindow, QDialog, QWidget#page { background: #f3f6fa; }
QLabel#heading { font-size: 25px; font-weight: 700; color: #17365a; }
QLabel#subtitle { color: #607187; padding-bottom: 8px; }
QLabel[runtime] { border: 1px solid #d9e1eb; border-radius: 7px; padding: 10px; font-weight: 600; }
QLabel[runtime="ok"] { background: #e9f6ed; color: #24683b; border-color: #a8d4b5; }
QLabel[runtime="waiting"] { background: #fff5df; color: #805b13; border-color: #e9cf91; }
QLabel[runtime="idle"] { background: #edf0f4; color: #53657b; }
QLabel#status { background: #eef4fb; color: #234e77; border: 1px solid #d7e4f2;
    border-radius: 7px; padding: 12px; font-weight: 600; }
QGroupBox { background: white; border: 1px solid #d9e1eb; border-radius: 9px;
    margin-top: 14px; padding: 20px 15px 15px; font-weight: 600; }
QGroupBox::title { subcontrol-origin: margin; left: 16px; padding: 0 6px; color: #234e77; }
QPushButton { background: white; border: 1px solid #cbd5e1; border-radius: 6px;
    padding: 8px 12px; min-height: 20px; }
QPushButton:hover { background: #edf5ff; border-color: #7ca8d5; }
QPushButton:pressed { background: #dcecff; }
QPushButton#primary { background: #2369af; border-color: #2369af; color: white; font-weight: 600; }
QPushButton#primary:hover { background: #19588f; }
QPushButton#stop { background: #c43e48; border-color: #c43e48; color: white; font-weight: 600; }
QPushButton#stop:hover { background: #a92e38; }
QPushButton:disabled, QPushButton#primary:disabled, QPushButton#stop:disabled {
    background: #edf0f4; border-color: #e0e5ec; color: #98a3b2; }
QLineEdit, QSpinBox, QComboBox { background: #f8fafc; border: 1px solid #cbd5e1;
    border-radius: 5px; padding: 7px; min-height: 20px; selection-background-color: #2369af; }
QLineEdit:focus, QSpinBox:focus, QComboBox:focus { border-color: #2369af; background: white; }
QComboBox::drop-down { border: none; width: 24px; }
QPlainTextEdit { background: #f8fafc; border: 1px solid #d9e1eb; border-radius: 6px;
    font-family: monospace; font-size: 12px; padding: 8px; }
QTabWidget::pane { background: white; border: 1px solid #d9e1eb; border-radius: 7px; }
QTabBar::tab { background: #e9eef5; padding: 12px 22px; margin-right: 4px;
    border-top-left-radius: 6px; border-top-right-radius: 6px; color: #53657b; }
QTabBar::tab:selected { background: white; color: #1d5e9e; font-weight: 600; }
QScrollArea { border: none; background: transparent; }
QTableWidget { background: white; alternate-background-color: #f3f7fc; border: 1px solid #d9e1eb;
    gridline-color: #e5eaf1; selection-background-color: #dcecff; selection-color: #17365a; }
QHeaderView::section { background: #eef3f9; border: none; padding: 9px; color: #365475; font-weight: 600; }
QCheckBox { spacing: 9px; padding: 5px 0; }
QCheckBox::indicator { width: 18px; height: 18px; }
'''
