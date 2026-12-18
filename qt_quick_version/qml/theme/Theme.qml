pragma Singleton
import QtQuick

QtObject {
    // Linear 浅色 Ash 表面与边框令牌
    readonly property color sidebar: "#F3F4F6"
    readonly property color background: "#F8F9FB"
    readonly property color navigation: "#F3F4F6"
    readonly property color surface: "#FFFFFF"
    readonly property color raised: "#F3F4F6"
    readonly property color plotArea: "#FFFFFF"
    readonly property color border: "#E5E7EB"
    readonly property color borderHover: "#D1D5DB"
    readonly property color surfaceHover: "#F9FAFB"
    readonly property color grid: "#E5E7EB"

    // 文字层级
    readonly property color text: "#111827"
    readonly property color secondary: "#4B5563"
    readonly property color muted: "#9CA3AF"

    // 主操作与分段选中
    readonly property color accent: "#1D4ED8"
    readonly property color accentHover: "#1E40AF"
    readonly property color accentSoft: "#EFF6FF"
    readonly property color segmentActive: "#18181B"

    // 语义色
    readonly property color success: "#059669"
    readonly property color successSoft: "#ECFDF5"
    readonly property color warning: "#D97706"
    readonly property color warningSoft: "#FFFBEB"
    readonly property color error: "#DC2626"
    readonly property color errorSoft: "#FEF2F2"

    // 曲线与通道色
    readonly property color roll: "#D73651"
    readonly property color pitch: "#008875"
    readonly property color yaw: "#2164C8"
    readonly property color gx: "#D73651"
    readonly property color gy: "#008875"
    readonly property color gz: "#2164C8"

    // 字体与字号令牌
    readonly property string fontBody: "Microsoft YaHei UI"
    readonly property string fontMono: "Cascadia Mono"
    readonly property int fontTitle: 15
    readonly property int fontSection: 13
    readonly property int fontText: 12
    readonly property int fontCaption: 11
    readonly property int fontKpi: 20

    // 尺寸、圆角与间距令牌
    readonly property int controlHeight: 30
    readonly property int radiusSmall: 6
    readonly property int radiusCard: 10
    readonly property int spaceSm: 8
    readonly property int spaceMd: 12
    readonly property int space: 16
    readonly property int pagePadding: 16
}
