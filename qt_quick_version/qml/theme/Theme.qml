pragma Singleton
import QtQuick

QtObject {
    property bool darkMode: true

    // 双主题表面与边框令牌（深色中性碳黑精密仪器风，浅色柔和低饱和）
    readonly property color sidebar: darkMode ? "#0F1115" : "#E6E9EE"
    readonly property color background: darkMode ? "#0C0D10" : "#EFF1F4"
    readonly property color navigation: darkMode ? "#0F1115" : "#E6E9EE"
    readonly property color surface: darkMode ? "#14161B" : "#F7F8FA"
    readonly property color raised: darkMode ? "#1B1E25" : "#EAECEF"
    readonly property color plotArea: darkMode ? "#090A0D" : "#F4F6F8"
    readonly property color border: darkMode ? "#23262E" : "#D5DBE3"
    readonly property color borderHover: darkMode ? "#323744" : "#BDC5D1"
    readonly property color surfaceHover: darkMode ? "#222630" : "#ECEFF3"
    readonly property color grid: darkMode ? "#181B22" : "#D5DBE3"

    // 高对比度文字层级
    readonly property color text: darkMode ? "#F4F6F9" : "#111622"
    readonly property color secondary: darkMode ? "#9CA3AF" : "#2D3748"
    readonly property color muted: darkMode ? "#6B7280" : "#5A6577"

    // 主操作与分段选中
    readonly property color accent: darkMode ? "#5E6AD2" : "#4F46E5"
    readonly property color accentHover: darkMode ? "#6F7BF0" : "#4338CA"
    readonly property color accentSoft: darkMode ? "#1C2038" : "#EEF2FF"
    readonly property color segmentActive: darkMode ? "#232732" : "#FFFFFF"

    // 语义色
    readonly property color success: darkMode ? "#34D399" : "#059669"
    readonly property color successSoft: darkMode ? "#142D27" : "#ECFDF5"
    readonly property color warning: darkMode ? "#FBBF24" : "#D97706"
    readonly property color warningSoft: darkMode ? "#332915" : "#FFFBEB"
    readonly property color error: darkMode ? "#F87171" : "#DC2626"
    readonly property color errorSoft: darkMode ? "#351C21" : "#FEF2F2"

    // 曲线与通道色
    readonly property color roll: darkMode ? "#FB7185" : "#D73651"
    readonly property color pitch: darkMode ? "#2DD4BF" : "#008875"
    readonly property color yaw: darkMode ? "#60A5FA" : "#2164C8"
    readonly property color gx: darkMode ? "#FB7185" : "#D73651"
    readonly property color gy: darkMode ? "#2DD4BF" : "#008875"
    readonly property color gz: darkMode ? "#60A5FA" : "#2164C8"

    // 字体与字号令牌
    readonly property string fontBody: "Microsoft YaHei UI"
    readonly property string fontMono: "Cascadia Mono"
    readonly property int fontTitle: 16
    readonly property int fontSection: 14
    readonly property int fontText: 13
    readonly property int fontCaption: 12
    readonly property int fontKpi: 22

    // 尺寸、圆角与间距令牌
    readonly property int controlHeight: 30
    readonly property int radiusSmall: 6
    readonly property int radiusCard: 8
    readonly property int spaceSm: 8
    readonly property int spaceMd: 12
    readonly property int space: 16
    readonly property int spaceLg: 24
    readonly property int pagePadding: 16
}
