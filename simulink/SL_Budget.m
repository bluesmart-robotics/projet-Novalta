classdef SL_Budget < matlab.System
    % Bilan du plateau : masse, puissance et prix des capteurs, du calculateur et des
    % fixations / câbles. Entrée : bloc « Plateau capteurs ». Sortie : [masse (kg),
    % puissance (W), prix (k€)] ; le détail s'affiche dans la fenêtre de commande. Calcul : sl_bilan.

    properties (Nontunable)
        % Calculateur embarqué (auto : selon le débit des LiDAR et le nombre de caméras)
        Calculateur = 'auto'
        % Fixations, câbles, conversion d'énergie (part ajoutée à la masse et à la puissance)
        Frais = 0.20
    end

    properties (Constant, Hidden)
        CalculateurSet = matlab.system.StringSet({'auto', 'Orin Nano', 'Orin NX', 'AGX Orin', 'aucun'})
    end

    properties (Access = private)
        Y = zeros(1, 3)
        Fait = false
    end

    methods (Access = protected)
        function y = stepImpl(obj, D)
            if ~obj.Fait
                A = sl_architecture(D);
                B = sl_bilan(A, struct('calculateur', cle_calculateur(obj.Calculateur), 'frais', obj.Frais));
                sl_bilan_afficher(B, 'budget');
                obj.Y = [B.masse, B.puissance, B.prix / 1000];
                obj.Fait = true;
            end
            y = obj.Y;
        end

        function resetImpl(obj)
            obj.Fait = false;
        end

        function n = getNumInputsImpl(~)
            n = 1;
        end

        function n = getNumOutputsImpl(~)
            n = 1;
        end

        function sz = getOutputSizeImpl(~)
            sz = [1 3];
        end

        function dt = getOutputDataTypeImpl(~)
            dt = 'double';
        end

        function c = isOutputComplexImpl(~)
            c = false;
        end

        function f = isOutputFixedSizeImpl(~)
            f = true;
        end

        function n = getInputNamesImpl(~)
            n = 'plateau';
        end

        function n = getOutputNamesImpl(~)
            n = 'kg, W, k€';
        end
    end

    methods (Access = protected)
        function icone = getIconImpl(~)
            icone = {'Bilan du plateau', 'kg · W · k€'};
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header('SL_Budget', 'Title', 'Bilan du plateau', ...
                'Text', ['Masse, puissance et prix du plateau : capteurs + calculateur + fixations. ' ...
                'Sortie : [kg, W, k€]. Détail dans la fenêtre de commande.']);
        end

        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end

        function flag = showSimulateUsingImpl
            flag = false;
        end
    end
end

function cle = cle_calculateur(nom)
switch nom
    case 'Orin Nano', cle = 'cpu_orin_nano';
    case 'Orin NX',   cle = 'cpu_orin_nx';
    case 'AGX Orin',  cle = 'cpu_agx_orin';
    otherwise,        cle = nom;          % 'auto' ou 'aucun'
end
end
